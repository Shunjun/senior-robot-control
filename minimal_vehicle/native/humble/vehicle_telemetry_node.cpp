#include "depth_input.hpp"
#include "../observation_limits.hpp"
#include "sweep_fusion.hpp"
#include <lslidar_msgs/msg/terrain_sweep.hpp>
#include <lslidar_msgs/msg/terrain_risk.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <chrono>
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
namespace {
std::int64_t nanos(const builtin_interfaces::msg::Time& stamp) {
    return static_cast<std::int64_t>(stamp.sec)*1000000000LL+stamp.nanosec;
}
using TimedSweep = lslidar_msgs::msg::TimedSweep;
using CompensatedSweep = lslidar_msgs::msg::CompensatedSweep;
using TerrainFrame = lslidar_msgs::msg::TerrainFrame;
using TerrainRisk = lslidar_msgs::msg::TerrainRisk;
using TerrainSweep = lslidar_msgs::msg::TerrainSweep;
using LaserScan = sensor_msgs::msg::LaserScan;
using Transform = geometry_msgs::msg::TransformStamped;
using Clock = std::chrono::steady_clock;
constexpr size_t queue_depth = 16;  // More than one second at the driver's 12 Hz maximum.

std::optional<depth::Pose> extrinsic(const geometry_msgs::msg::Transform& t, bool terrain) {
    const auto& q = t.rotation;
    const tf2::Quaternion rotation(q.x, q.y, q.z, q.w);
    if (!(std::abs(rotation.length2()-1) < 1e-5)) return std::nullopt;
    double roll, pitch, yaw;
    tf2::Matrix3x3(rotation).getRPY(roll, pitch, yaw);
    if (!std::isfinite(t.translation.x) || !std::isfinite(t.translation.y) ||
        !std::isfinite(t.translation.z)) return std::nullopt;
    //Compatible: planar installation is part of the v1 geometry contract.
    if (!terrain && (std::abs(roll)>1e-6 || std::abs(pitch)>1e-6)) return std::nullopt;
    return depth::Pose{t.translation.x,t.translation.y,t.translation.z,roll,pitch,yaw};
}

deskew::Sweep decode(const TimedSweep& raw) {
    deskew::Sweep sweep{raw.source, raw.circle, raw.end_time, {}};
    sweep.beams.reserve(raw.beams.size());
    for (const auto& b : raw.beams) {
        auto state = deskew::State::unknown;
        if (b.state == b.HIT && b.raw_mm) state = deskew::State::hit;
        if (b.state == b.CLEAR) state = deskew::State::clear;
        sweep.beams.push_back({b.packet, b.group, b.echo, b.start_angle, b.end_angle,
            b.raw_mm, b.intensity, b.angle, b.received_at, b.time, b.time_uncertainty, state});
    }
    return sweep;
}

CompensatedSweep encode_sweep(const TimedSweep& raw, const Transform& installation,
                              const FusedSweep& fused, const std::string& prediction_source) {
    CompensatedSweep out;
    out.raw = raw;
    out.header = installation.header;
    out.body_from_sensor = installation.transform;
    out.prediction_source = prediction_source;
    out.prediction_version = fused.result->prediction_version;
    out.algorithm_version = fused.decisions ? 2 : 1;
    out.beams.reserve(fused.result->beams.size());
    for (const auto& b : fused.result->beams) {
        auto& item = out.beams.emplace_back();
        item.state = static_cast<uint8_t>(b.state);
        item.geometry_valid = b.geometry_valid;
        item.origin_x = b.origin.x;
        item.origin_y = b.origin.y;
        item.origin_yaw = b.origin.yaw;
        item.endpoint_x = b.endpoint.x;
        item.endpoint_y = b.endpoint.y;
        item.position_uncertainty = b.position_uncertainty;
        item.yaw_uncertainty = b.yaw_uncertainty;
    }
    auto& scan = out.projection;
    const auto& p = fused.projection;
    scan.header = out.header;
    scan.angle_min = p.angle_min;
    scan.angle_increment = p.angle_increment;
    scan.angle_max = p.angle_min + (p.ranges.size()-1)*p.angle_increment;
    scan.range_min = p.range_min;
    scan.range_max = p.range_max;
    scan.ranges.assign(p.ranges.begin(), p.ranges.end());
    return out;
}

TerrainSweep encode_terrain(CompensatedSweep message, const std::vector<BeamDecision>& decisions) {
    TerrainSweep record;
    record.sweep=std::move(message);
    record.decisions.reserve(decisions.size());
    for (const auto& d : decisions) {
        auto& item=record.decisions.emplace_back();
        item.body_return=d.body_return;
        item.lidar_only=d.lidar_only;
        item.selected=d.selected;
        item.attitude=d.attitude;
        item.ground=d.ground;
        item.match=d.match;
        item.hit=d.hit;
        item.obstacle=d.obstacle;
        item.free_m=d.free_m;
        item.revoke_m=d.revoke_m;
        item.stamp=d.stamp;
        item.datum=d.datum;
        item.generation=d.generation;
    }
    return record;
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
        wheel_ = create_subscription<Odometry>(wheel, rclcpp::SensorDataQoS().keep_last(128),
            [this](Odometry::ConstSharedPtr msg) {
                if (msg->child_frame_id != sample_.body_frame || !fresh(nanos(msg->header.stamp))) return;
                const auto& v = msg->twist.twist.linear;
                filter_.wheel(nanos(msg->header.stamp), v.x, v.y, msg->twist.twist.angular.z);
            });
        if (std::string(wheel_->get_topic_name()) == odom_->get_topic_name())
            throw std::invalid_argument("fused wheel input");
        try {
            publisher_ = create_publisher<std_msgs::msg::String>("/senior/vehicle_telemetry", 1);
        } catch (const rclcpp::exceptions::RCLError& e) {
            RCLCPP_WARN(get_logger(), "Display telemetry unavailable: %s", e.what());
        }
        // Opt in only with the corresponding C2 consumer. Never publish v2
        // geometry to a v1 map writer, or feed both channels for one circle.
        const auto topic=declare_parameter<std::string>("terrain_sweep_topic","");
        if (topic.empty())
            compensated_ = create_publisher<CompensatedSweep>("/lidar/compensated_sweep", queue_depth);
        else
            terrain_ = create_publisher<TerrainSweep>(topic,queue_depth);
        projection_ = create_publisher<LaserScan>("/lidar/body_scan", rclcpp::SensorDataQoS());
        scan_ = create_subscription<TimedSweep>(
            declare_parameter<std::string>("timed_sweep_topic", "/lidar/timed_sweep"),
            rclcpp::SensorDataQoS().keep_last(queue_depth),
            [this](TimedSweep::ConstSharedPtr message) { observe_sweep(std::move(message)); });
        imu_ = create_subscription<sensor_msgs::msg::Imu>(
            declare_parameter<std::string>("raw_imu_topic", "/imu/data_raw"),
            rclcpp::SensorDataQoS().keep_last(128),
            [this](sensor_msgs::msg::Imu::ConstSharedPtr message) {
                observe_imu(*message);
                if (depth_ && (!terrain_ || !pose_updated_)) observe_depth_pose(*message);
            });
        if (std::string(imu_->get_topic_name()) == "/minimal_vehicle/imu_corrected")
            throw std::invalid_argument("localization requires raw IMU");
        if (terrain_) {
            depth_=std::make_unique<DepthInput>(*this,buffer_,sample_.body_frame);
            match_projection_=create_publisher<LaserScan>("/lidar/match_scan",rclcpp::SensorDataQoS());
            live_depth_=create_publisher<TerrainFrame>("/terrain/live",rclcpp::SensorDataQoS());
            risk_=create_publisher<TerrainRisk>("/terrain/risk",rclcpp::SensorDataQoS());
            depth_->on_reset=[this] {
                TerrainRisk retired;
                retired.source=sample_.source_id;
                retired.generation=depth_->window.generation();
                retired.epoch_only=true;
                retired.scan.header.stamp=now();
                risk_->publish(retired);
            };
            depth_->on_frame=[this](depth::Time previous,bool measured,const depth::OutsideImage& outside) {
                TerrainFrame live,stable;
                const auto& window=depth_->window;
                if (measured) {
                    depth::observe_frame(window,witnesses_,previous,sample_.source_id,depth_->capability,live,stable);
                    if (!stable.cells.empty()) enqueue(std::move(stable));
                    if (depth_->capability)
                        support_.annotate(window,*depth_->capability,live,outside);
                } else {
                    live.source=sample_.source_id;
                    live.generation=window.generation();
                    live.stamp=window.last_stamp();
                    live.previous=previous;
                    support_={};
                }
                live_depth_->publish(live);
            };
            try {
                // Same body_filter_args and min_range as this run's driver.
                body_frame_=declare_parameter<std::string>("body_filter_frame","");
                min_range_=declare_parameter<double>("min_range",.15);
                body_filter_=declare_parameter<std::vector<double>>("body_filter",std::vector<double>{});
            } catch (const std::exception& e) {
                RCLCPP_WARN(get_logger(),"Body filter unavailable: %s",e.what());
            }
        }
        try {
            auto image = declare_parameter<std::string>("depth_topic", "");
            auto info = declare_parameter<std::string>("depth_info_topic", "");
            if (!image.empty() && !info.empty()) {
                if (!depth_) depth_=std::make_unique<DepthInput>(*this,buffer_,sample_.body_frame);
                depth_->subscribe(image,info);
            }
        } catch (const std::exception& e) {
            RCLCPP_WARN(get_logger(), "Optional depth input unavailable: %s", e.what());
            if (!terrain_) depth_.reset();
        }
    }
private:
    using Odometry = nav_msgs::msg::Odometry;
    bool fresh(int64_t stamp) {
        const auto clock = now().nanoseconds();
        if (clock < last_clock_) {
            pending_.clear();
            order_.rewind_clock();
            fusion_ = {};
            filter_ = {};
            frames_.clear();
            depth_bytes_=0;
            if (depth_) depth_->reset();
            display_yaw_.rewind_clock();
            matcher_.reset();
            sample_ = {};
            sample_.source_id = boost::uuids::to_string(boost::uuids::random_generator()());
        }
        last_clock_ = clock;
        const auto age = clock - stamp;
        return stamp > 0 && age >= 0 && age < 1000000000;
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

    // Bound a lidar outage by the journal budget. A completed observation
    // no longer requires the pose interpolation history to remain resident.
    std::size_t depth_bytes_=0;
    std::deque<TerrainFrame> frames_;
    static std::size_t frame_bytes(const TerrainFrame& f) {
        // CDR string, alignment, four 64-bit fields, XY and sequence length.
        return 64+f.source.size()+4*f.cells.size();
    }
    void enqueue(TerrainFrame frame) {
        if (!frames_.empty() && frames_.back().generation!=frame.generation) {
            frames_.clear();
            depth_bytes_=0;
        }
        const auto size=frame_bytes(frame);
        frames_.push_back(std::move(frame));
        depth_bytes_+=size;
        while (depth_bytes_>native::observation_limit) {
            RCLCPP_WARN(get_logger(),"Lidar backlog exceeded journal budget, retiring oldest terrain frame");
            depth_bytes_-=frame_bytes(frames_.front());
            frames_.pop_front();
        }
    }
    void attach_frames(TerrainSweep& record,depth::Time end) {
        // CDR upper bounds per raw/XY/use tuple: 64+72+56. Reserve
        // metadata (8192), bounded names, transforms and envelope as well.
        std::size_t used=8192+4096+192*record.sweep.beams.size()+4*record.sweep.projection.ranges.size();
        while (!frames_.empty() && frames_.front().stamp<=end) {
            const auto size=frame_bytes(frames_.front());
            if (used+size>native::observation_limit) break;
            if (frames_.front().generation==record.generation) {
                record.depth.push_back(std::move(frames_.front()));
                used+=size;
            }
            depth_bytes_-=size;
            frames_.pop_front();
        }
    }

    depth::EvidenceHistory witnesses_;
    std::unique_ptr<DepthInput> depth_;
    std::string body_frame_;
    std::vector<double> body_filter_;
    double min_range_=.15;
    bool pose_updated_ = false;
    void observe_depth_pose(const sensor_msgs::msg::Imu& msg) {
        const auto t = nanos(msg.header.stamp);
        if (t <= 0 || t > last_clock_ || last_clock_ - t >= depth::history_ns) return;
        std::optional<depth::Pose> pose;
        if (pose_updated_ && sample_.attitude) {
            const auto& a = *sample_.attitude;
            pose = depth::Pose{filter_.pose.x, filter_.pose.y, 0, a.roll, a.pitch, filter_.pose.yaw};
        }
        try {
            depth_->observe(t, pose, !pose_updated_ || filter_.continuous_pose());
        } catch (const std::exception& e) {
            RCLCPP_WARN(get_logger(), "Skipped depth pose: %s", e.what());
        }
    }

    void observe_imu(const sensor_msgs::msg::Imu& message) {
        pose_updated_ = false;
        sample_.attitude.reset();
        if (message.header.frame_id.empty() || !fresh(nanos(message.header.stamp))) return;
        // ROS Imu's explicit unavailable sentinel is an absent formula input, not a quality gate.
        try {
            const auto t = buffer_.lookupTransform(sample_.body_frame, message.header.frame_id,
                                                  rclcpp::Time(message.header.stamp));
            const auto& q = message.orientation;
            const auto& b = t.transform.rotation;
            if (message.orientation_covariance[0] != -1)
                sample_.attitude = body_attitude(nanos(message.header.stamp), message.header.frame_id,
                                                 {q.x,q.y,q.z,q.w}, {b.x,b.y,b.z,b.w});
            if (message.angular_velocity_covariance[0] != -1) {
                const auto& w = message.angular_velocity;
                const auto z = tf2::Matrix3x3(tf2::Quaternion(b.x,b.y,b.z,b.w))[2]
                                   .dot(tf2::Vector3(w.x,w.y,w.z));
                const auto stamp = nanos(message.header.stamp);
                if (filter_.gyro(stamp,z)) {
                    // drain() can publish pending sweeps and apply scan corrections.
                    display_yaw_.observe(stamp, filter_.rates.wz, Clock::now());
                    pose_updated_ = true;
                    // Freeze attitude and camera support before this circle can correct the EKF.
                    if (terrain_) observe_depth_pose(message);
                    drain();
                    publish_pose(message.header.stamp);
                }
            }
        } catch (const tf2::TransformException&) {
            // Installation input not received: retain no invented orientation or identity TF.
        }
    }
    struct Pending {
        TimedSweep::ConstSharedPtr raw;
        deskew::Sweep sweep;
        SweepWindow times;
        Clock::time_point received;
    };

    void observe_sweep(TimedSweep::ConstSharedPtr raw) {
        // BeamTiming bounds unfinished circles at 32768 + one final packet.
        if (raw->frame_id.empty() || raw->frame_id == sample_.body_frame ||
            raw->source.size() > 256 || raw->frame_id.size() > 256 || raw->beams.size() > 32800)
            return;
        auto sweep = decode(*raw);
        const auto times = window(sweep, raw->projection_bins);
        if (!times || !fresh(times->end_ns)) return;
        drain();
        if (pending_.size() >= queue_depth) {
            RCLCPP_ERROR(get_logger(), "Timed sweep queue full, rejected %s/%llu",
                         raw->source.c_str(), static_cast<unsigned long long>(raw->circle));
            filter_.missing();
            return;
        }
        if (!order_.accept(sweep, times->end_ns)) return;
        pending_.push_back({std::move(raw), std::move(sweep), *times, Clock::now()});
        drain();
    }

    // Vendor installation is a fixed TF. Check both ends of the
    // acquisition interval at explicit ROS times, never fall back to latest.
    std::optional<Transform> installation(const Pending& p) {
        const auto& frame = p.raw->frame_id;
        const auto stamp = rclcpp::Time(p.times.end_ns, RCL_ROS_TIME);
        try {
            auto tf = buffer_.lookupTransform(sample_.body_frame, frame, stamp);
            if (p.times.oldest >= 1e-9) {
                const auto start = rclcpp::Time(std::llround(p.times.oldest*1e9L), RCL_ROS_TIME);
                if (buffer_.lookupTransform(sample_.body_frame, frame, start).transform != tf.transform)
                    return std::nullopt;
            }
            tf.header.stamp = stamp;
            return tf;
        } catch (const tf2::TransformException&) {
            return std::nullopt;
        }
    }

    void drain() {
        while (!pending_.empty()) {
            const auto& p = pending_.front();
            if (Clock::now()-p.received >= std::chrono::seconds(1) ||
                now().nanoseconds()-p.times.end_ns >= 1000000000) {
                RCLCPP_WARN(get_logger(), "Expired sweep %s/%llu waiting for installation or prediction",
                            p.sweep.source.c_str(), static_cast<unsigned long long>(p.sweep.circle));
                filter_.missing();
                pending_.pop_front();
                continue;
            }
            try {
                if (!publish_sweep(p)) return;
            } catch (const std::exception& error) {
                RCLCPP_WARN(get_logger(),"Skipping circle %llu: %s",
                    static_cast<unsigned long long>(p.sweep.circle),error.what());
                filter_.missing();
            }
            pending_.pop_front();
        }
    }

    bool publish_sweep(const Pending& p) {
        const auto tf = installation(p);
        if (!tf) return false;
        const auto mount = extrinsic(tf->transform,bool(terrain_));
        if (!mount) return false;
        std::optional<TerrainInput> input;
        if (terrain_) {
            input.emplace(TerrainInput{depth_->poses,depth_->window,*mount});
            if (body_frame_==p.raw->frame_id) {
                input->filter=installed_filter(body_filter_,*mount);
                input->min_range=min_range_;
            }
        }
        const auto fused = fusion_.process(filter_,matcher_,p.sweep,p.times,
            {mount->x,mount->y,mount->yaw},deskew::compensate,input ? &*input : nullptr);
        if (!fused) return false;
        auto message = encode_sweep(*p.raw, *tf, *fused, sample_.source_id);
        if (terrain_) {
            auto record=encode_terrain(std::move(message),*fused->decisions);
            record.generation=depth_->window.generation();
            attach_frames(record,p.times.end_ns);
            terrain_->publish(record);
            match_projection_->publish(record.sweep.projection);
            auto live=record.sweep.projection;
            const auto risks=project_obstacles(*fused->result,p.times.bins,*fused->decisions);
            live.ranges.assign(risks.ranges.begin(),risks.ranges.end());
            projection_->publish(live);
            // A pending sweep can complete after an odometry reset. Never
            // relabel a pre-reset projection as evidence of the new epoch.
            if (p.times.end_ns>=depth_->epoch_start) {
                TerrainRisk risk;
                risk.source=record.sweep.prediction_source;
                risk.generation=record.generation;
                risk.scan=std::move(live);
                try { risk_->publish(risk); }
                catch (const std::exception& e) {
                    RCLCPP_WARN(get_logger(),"Skipped terrain projection: %s",e.what());
                }
            }
        } else {
            compensated_->publish(message);
            projection_->publish(message.projection);
        }
        display(*fused, p.times.end_ns);
        return true;
    }

    void display(const FusedSweep& fused, int64_t current) {
        ++sample_.sequence;
        sample_.end_ns = current;
        sample_.start_ns.reset();
        sample_.rates.reset();
        sample_.valid = fused.match.valid;
        sample_.reason = fused.match.reason;
        if (fused.motion) {
            sample_.start_ns = fused.motion->start;
            sample_.rates = fused.motion->rates;
        }
        if (publisher_) {
            try {
                std_msgs::msg::String output;
                sample_.imu_yaw = display_yaw_.read(now().nanoseconds(), Clock::now());
                output.data = encode(sample_);
                publisher_->publish(output);
            } catch (const rclcpp::exceptions::RCLError& e) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                     "Display publication failed: %s", e.what());
            }
        }
    }
    LidarEkf filter_;
    int64_t last_clock_ = 0;
    SweepOrder order_;
    SweepFusion fusion_;
    std::deque<Pending> pending_;
    depth::LiveSupport support_;
    rclcpp::Publisher<TerrainRisk>::SharedPtr risk_;
    rclcpp::Publisher<TerrainFrame>::SharedPtr live_depth_;
    rclcpp::Publisher<TerrainSweep>::SharedPtr terrain_;
    rclcpp::Publisher<CompensatedSweep>::SharedPtr compensated_;
    rclcpp::Publisher<LaserScan>::SharedPtr projection_,match_projection_;
    rclcpp::Publisher<Odometry>::SharedPtr odom_;
    rclcpp::Subscription<Odometry>::SharedPtr wheel_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
    sm::LocalMatcher matcher_;
    Sample sample_;
    DisplayYaw display_yaw_;
    tf2_ros::Buffer buffer_;
    tf2_ros::TransformListener listener_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
    rclcpp::Subscription<TimedSweep>::SharedPtr scan_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_;
};
}
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<minimal_vehicle::telemetry::VehicleTelemetry>());
    rclcpp::shutdown();
    return 0;
}
