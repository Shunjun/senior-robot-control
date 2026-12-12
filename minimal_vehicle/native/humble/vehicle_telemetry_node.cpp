#include "vehicle_telemetry.hpp"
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
// 将 ROS 秒与纳秒合并为有符号纳秒时间戳。
std::int64_t nanos(const builtin_interfaces::msg::Time& stamp) {
    return static_cast<std::int64_t>(stamp.sec)*1000000000LL+stamp.nanosec;
}
// 从三维变换提取平面平移和航向。
Pose planar(const geometry_msgs::msg::Transform& t) {
    double roll, pitch, yaw;
    tf2::Matrix3x3(tf2::Quaternion(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w))
        .getRPY(roll, pitch, yaw);
    return {t.translation.x, t.translation.y, yaw};
}
}
class VehicleTelemetry final : public rclcpp::Node {
public:
    // 生成本次遥测来源标识，配置发布器及只保留最新样本的传感器订阅。
    VehicleTelemetry() : Node("vehicle_telemetry"), buffer_(get_clock()), listener_(buffer_) {
        sample_.source_id = boost::uuids::to_string(boost::uuids::random_generator()());
        // Deployment fixes the body to the vendor's existing installation parent.
        publisher_ = create_publisher<std_msgs::msg::String>("/senior/vehicle_telemetry", 1);
        auto qos = rclcpp::SensorDataQoS().keep_last(1);
        scan_ = create_subscription<sensor_msgs::msg::LaserScan>(
            declare_parameter<std::string>("scan_topic", "/scan"), qos,
            // 把收到的雷达帧交给持续匹配流程。
            [this](sensor_msgs::msg::LaserScan::ConstSharedPtr message) { observe_scan(*message); });
        imu_ = create_subscription<sensor_msgs::msg::Imu>(
            declare_parameter<std::string>("raw_imu_topic", "/imu/data_raw"), qos,
            // 把原始 IMU 消息交给姿态换算流程。
            [this](sensor_msgs::msg::Imu::ConstSharedPtr message) { observe_imu(*message); });
    }
private:
    // 先清除旧姿态，只有方向可用且取得同时间安装变换时才更新。
    void observe_imu(const sensor_msgs::msg::Imu& message) {
        sample_.attitude.reset();
        // ROS Imu's explicit unavailable sentinel is an absent formula input, not a quality gate.
        if (message.orientation_covariance[0] == -1) return;
        try {
            const auto t = buffer_.lookupTransform(sample_.body_frame, message.header.frame_id,
                                                  rclcpp::Time(message.header.stamp));
            const auto& q = message.orientation;
            const auto& b = t.transform.rotation;
            sample_.attitude = body_attitude(nanos(message.header.stamp), message.header.frame_id,
                                             {q.x,q.y,q.z,q.w}, {b.x,b.y,b.z,b.w});
        } catch (const tf2::TransformException&) {
            // Installation input not received: retain no invented orientation or identity TF.
        }
    }
    // 用连续匹配器处理扫描，匹配有效时按两帧外参计算速度，发布结果并更新计时基准。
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
        if (result.valid && previous_) {
            try {
                const auto start = buffer_.lookupTransform(sample_.body_frame, message.header.frame_id,
                                                           rclcpp::Time(*previous_, RCL_ROS_TIME));
                const auto end = buffer_.lookupTransform(sample_.body_frame, message.header.frame_id,
                                                         rclcpp::Time(message.header.stamp));
                sample_.rates = body_rates(result.sensor_delta, planar(start.transform),
                                           planar(end.transform), (current-*previous_)/1e9);
            } catch (const tf2::TransformException&) {
                // Missing installation input does not alter the original matcher result/cache.
            }
        }
        std_msgs::msg::String output;
        output.data = encode(sample_);
        publisher_->publish(output);
        if (result.valid || result.reason == "initializing") previous_ = current;
        else { origin_.reset(); previous_.reset(); }
    }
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
// 初始化 ROS 并运行遥测节点，退出后关闭上下文。
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<minimal_vehicle::telemetry::VehicleTelemetry>());
    rclcpp::shutdown();
    return 0;
}
