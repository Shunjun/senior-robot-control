#include "lidar_ekf.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <cmath>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <boost/uuid/random_generator.hpp>
#include <boost/uuid/uuid_io.hpp>

namespace minimal_vehicle::telemetry {
namespace sm = senior_motion_estimation::scan_matching;
namespace {
std::int64_t nanos(const builtin_interfaces::msg::Time& stamp) {
    return static_cast<std::int64_t>(stamp.sec)*1000000000LL+stamp.nanosec;
}
Pose planar(const geometry_msgs::msg::Transform& t) {
    double roll, pitch, yaw;
    tf2::Matrix3x3(tf2::Quaternion(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w))
        .getRPY(roll, pitch, yaw);
    return {t.translation.x, t.translation.y, yaw};
}
}
class VehicleTelemetry final : public rclcpp::Node {
public:
    VehicleTelemetry() : Node("vehicle_telemetry"), buffer_(get_clock()), listener_(buffer_) {
        sample_.source_id = boost::uuids::to_string(boost::uuids::random_generator()());
        // Deployment fixes the body to the vendor's existing installation parent.
        odom_ = create_publisher<Odometry>("/odom_combined", 10);
        broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        const auto wheel = declare_parameter<std::string>("wheel_topic", "/odom");
        wheel_ = create_subscription<Odometry>(wheel, rclcpp::SensorDataQoS(),
            [this](Odometry::ConstSharedPtr msg) {
                if (msg->child_frame_id != sample_.body_frame || !fresh(msg->header.stamp)) return;
                const auto& v = msg->twist.twist.linear;
                filter_.wheel(nanos(msg->header.stamp), v.x, v.y);
            });
        if (std::string(wheel_->get_topic_name()) == odom_->get_topic_name())
            throw std::invalid_argument("fused wheel input");
        try {
            publisher_ = create_publisher<std_msgs::msg::String>("/senior/vehicle_telemetry", 1);
        } catch (const rclcpp::exceptions::RCLError& e) {
            RCLCPP_WARN(get_logger(), "Display telemetry unavailable: %s", e.what());
        }
        auto qos = rclcpp::SensorDataQoS().keep_last(1);
        scan_ = create_subscription<sensor_msgs::msg::LaserScan>(
            declare_parameter<std::string>("scan_topic", "/scan"), qos,
            [this](sensor_msgs::msg::LaserScan::ConstSharedPtr message) { observe_scan(*message); });
        imu_ = create_subscription<sensor_msgs::msg::Imu>(
            declare_parameter<std::string>("raw_imu_topic", "/imu/data_raw"), rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::Imu::ConstSharedPtr message) { observe_imu(*message); });
        if (std::string(imu_->get_topic_name()) == "/minimal_vehicle/imu_corrected")
            throw std::invalid_argument("localization requires raw IMU");
    }
private:
    using Odometry = nav_msgs::msg::Odometry;
    bool fresh(const builtin_interfaces::msg::Time& stamp) {
        const auto age = now().nanoseconds() - nanos(stamp);
        return age >= 0 && age < 1000000000;
    }

    void publish_pose(const builtin_interfaces::msg::Time& stamp) {
        Odometry msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = "odom_combined";
        msg.child_frame_id = sample_.body_frame;
        auto& pose = msg.pose.pose;
        pose.position.x = filter_.pose.x;
        pose.position.y = filter_.pose.y;
        pose.orientation.z = std::sin(filter_.pose.yaw/2);
        pose.orientation.w = std::cos(filter_.pose.yaw/2);
        msg.twist.twist.linear.x = filter_.rates.vx;
        msg.twist.twist.linear.y = filter_.rates.vy;
        msg.twist.twist.angular.z = filter_.rates.wz;
        constexpr int axis[] = {0, 1, 5};
        for (int i=0; i<3; ++i) {
            for (int j=0; j<3; ++j) {
                const int index = 6*axis[i]+axis[j];
                msg.pose.covariance[index] = filter_.covariance[3*i+j];
                msg.twist.covariance[index] = filter_.twist_cov[3*i+j];
            }
        }
        for (int i : {2,3,4}) msg.pose.covariance[7*i] = msg.twist.covariance[7*i] = 1e6;
        odom_->publish(msg);
        geometry_msgs::msg::TransformStamped tf;
        tf.header = msg.header;
        tf.child_frame_id = msg.child_frame_id;
        tf.transform.translation.x = pose.position.x;
        tf.transform.translation.y = pose.position.y;
        tf.transform.rotation = pose.orientation;
        broadcaster_->sendTransform(tf);
    }

    void observe_imu(const sensor_msgs::msg::Imu& message) {
        sample_.attitude.reset();
        // ROS Imu's explicit unavailable sentinel is an absent formula input, not a quality gate.
        try {
            const auto t = buffer_.lookupTransform(sample_.body_frame, message.header.frame_id,
                                                  rclcpp::Time(message.header.stamp));
            const auto& q = message.orientation;
            const auto& b = t.transform.rotation;
            if (message.angular_velocity_covariance[0] != -1 && fresh(message.header.stamp)) {
                const auto& w = message.angular_velocity;
                const auto z = tf2::Matrix3x3(tf2::Quaternion(b.x,b.y,b.z,b.w))[2]
                                   .dot(tf2::Vector3(w.x,w.y,w.z));
                const auto stamp = nanos(message.header.stamp);
                if (filter_.gyro(stamp,z)) {
                    last_gyro_ = stamp;
                    if (pending_ && pending_->end <= stamp) {
                        filter_.scan(*pending_);
                        pending_.reset();
                    }
                    publish_pose(message.header.stamp);
                }
            }
            if (message.orientation_covariance[0] == -1) return;
            sample_.attitude = body_attitude(nanos(message.header.stamp), message.header.frame_id,
                                             {q.x,q.y,q.z,q.w}, {b.x,b.y,b.z,b.w});
        } catch (const tf2::TransformException&) {
            // Installation input not received: retain no invented orientation or identity TF.
        }
    }
    void observe_scan(const sensor_msgs::msg::LaserScan& message) {
        const auto current = nanos(message.header.stamp);
        if (!origin_) origin_ = current;
        sm::LaserScan scan;
        scan.stamp = static_cast<double>(current-*origin_)/1e9;
        scan.angle_min = message.angle_min;
        scan.angle_increment = message.angle_increment;
        scan.range_min = message.range_min;
        scan.range_max = message.range_max;
        scan.ranges.assign(message.ranges.begin(), message.ranges.end());
        // One persistent original matcher; no new rejection rules, resets or decimation.
        const auto result = matcher_.update(scan);
        sample_.sequence++;
        sample_.end_ns = current;
        sample_.start_ns = result.valid ? previous_ : std::nullopt;
        sample_.valid = result.valid;
        sample_.reason = result.reason;
        sample_.rates.reset();
        pending_.reset();
        if (result.valid && previous_ && current > *previous_ && frame_ == message.header.frame_id) {
            try {
                const auto start = buffer_.lookupTransform(sample_.body_frame, message.header.frame_id,
                                                           rclcpp::Time(*previous_, RCL_ROS_TIME));
                const auto end = buffer_.lookupTransform(sample_.body_frame, message.header.frame_id,
                                                         rclcpp::Time(message.header.stamp));
                const auto motion = observation(*previous_, current, result.sensor_delta,
                    planar(start.transform), planar(end.transform), result.covariance);
                sample_.rates = motion.rates;
                if (fresh(message.header.stamp)) {
                    if (current > last_gyro_) pending_ = motion;
                    else filter_.scan(motion);
                } else filter_.missing();
            } catch (const tf2::TransformException&) {
                // Missing installation input does not alter the original matcher result/cache.
            }
        }
        frame_ = message.header.frame_id;
        if (!sample_.rates) filter_.missing();
        if (publisher_) {
            try {
                std_msgs::msg::String output;
                output.data = encode(sample_);
                publisher_->publish(output);
            } catch (const rclcpp::exceptions::RCLError& e) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                     "Display publication failed: %s", e.what());
            }
        }
        if (result.valid || result.reason == "initializing") previous_ = current;
        else { origin_.reset(); previous_.reset(); }
    }
    LidarEkf filter_;
    std::string frame_;
    int64_t last_gyro_ = 0;
    std::optional<ScanMotion> pending_;
    rclcpp::Publisher<Odometry>::SharedPtr odom_;
    rclcpp::Subscription<Odometry>::SharedPtr wheel_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
    sm::LocalMatcher matcher_;
    Sample sample_;
    std::optional<std::int64_t> origin_, previous_;
    tf2_ros::Buffer buffer_;
    tf2_ros::TransformListener listener_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_;
};
}
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<minimal_vehicle::telemetry::VehicleTelemetry>());
    rclcpp::shutdown();
    return 0;
}
