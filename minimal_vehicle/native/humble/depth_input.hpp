#pragma once
#include "../depth_image.hpp"
#include "../live_support.hpp"
#include <functional>
#include <map>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_ros/buffer.h>

namespace minimal_vehicle::telemetry {
class DepthInput {
    using Image=sensor_msgs::msg::Image;
    using Info=sensor_msgs::msg::CameraInfo;
    rclcpp::Node& node_;
    tf2_ros::Buffer& buffer_;
    std::string body_;
    std::map<depth::Time,Image::ConstSharedPtr> image_;
    std::map<depth::Time,Info::ConstSharedPtr> info_;
    rclcpp::Subscription<Image>::SharedPtr images_;
    rclcpp::Subscription<Info>::SharedPtr infos_;
    std::optional<double> clearance_;
    depth::Time latest_=0;

    template<class Ptr>
    void receive(std::map<depth::Time,Ptr>& pending,Ptr incoming) {
        try {
            const auto& stamp=incoming->header.stamp;
            if(stamp.sec<0 || stamp.nanosec>=1000000000u) return;
            const auto time=rclcpp::Time(stamp);
            const auto now=node_.now().nanoseconds();
            if(time.nanoseconds()<=window.last_stamp() || time.nanoseconds()>now) return;
            pending[time.nanoseconds()]=std::move(incoming);
            const auto oldest=now-depth::history_ns;
            image_.erase(image_.begin(),image_.upper_bound(oldest));
            info_.erase(info_.begin(),info_.upper_bound(oldest));
            consume();
        } catch(const std::exception& e) {
            RCLCPP_WARN(node_.get_logger(),"Skipped depth input: %s",e.what());
        }
    }

    void consume() {
        // Drain complete pairs in capture order. A lost member must never
        // hold up later complete frames, nor overwrite an IMU-pending pair.
        while (!image_.empty() && !info_.empty() && latest_) {
            const auto t=image_.begin()->first;
            if (t>latest_) return;
            info_.erase(info_.begin(),info_.lower_bound(t));
            if (info_.empty()) return;
            auto img=std::move(image_.begin()->second);
            image_.erase(image_.begin());
            if (info_.begin()->first!=t) continue;
            auto cal=std::move(info_.begin()->second);
            info_.erase(info_.begin());
            try { project(t,*img,*cal); }
            catch (const std::exception& e) {
                RCLCPP_WARN(node_.get_logger(),"Skipped depth pair: %s",e.what());
            }
        }
    }
    void project(depth::Time t,const Image& img,const Info& cal) {
        const auto& h=img.header;
        const auto stamp=rclcpp::Time(h.stamp);
        if(t<=0 || latest_-t>=depth::history_ns || h.frame_id.empty() ||
           h.frame_id!=cal.header.frame_id || cal.width!=img.width ||
           cal.height!=img.height || (img.encoding!="16UC1" && img.encoding!="32FC1"))
            return;
        const auto pose=poses.at(t);
        if(!pose) return;
        const auto tf=buffer_.lookupTransform(body_,h.frame_id,stamp).transform;
        const auto& q=tf.rotation;
        tf2::Quaternion rot(q.x,q.y,q.z,q.w);
        if(!(rot.length2()>0) || !std::isfinite(rot.length2())) return;
        depth::Pose mount{tf.translation.x,tf.translation.y,tf.translation.z};
        tf2::Matrix3x3(rot).getRPY(mount.roll,mount.pitch,mount.yaw);
        const auto& p=cal.p;
        // depth_topic is rectified in this camera's own optical frame.
        const depth::Camera camera{p[0],p[5],p[2],p[6]};
        const auto points=depth::decode(camera,mount,*pose,img.data,
            img.width,img.height,img.step,img.is_bigendian,img.encoding=="16UC1");
        const auto previous=window.last_stamp();
        std::optional<depth::RayImage> rays;
        if (capability && !points.empty())
            rays.emplace(depth::Projector(camera,mount,*pose),img.width,img.height,points);
        const bool measured=window.update(t,pose->x,pose->y,points,clearance_,rays?&*rays:nullptr);
        if (on_frame && window.last_stamp()==t)
            on_frame(previous,measured,{depth::Projector(camera,mount,*pose),
                double(img.width),double(img.height)});
    }
public:
    std::function<void(depth::Time,bool,const depth::OutsideImage&)> on_frame;
    std::function<void()> on_reset;
    depth::Time epoch_start=0;
    std::optional<depth::Capability> capability;
    depth::History poses;
    depth::Window window;
    DepthInput(rclcpp::Node& node,tf2_ros::Buffer& buffer,std::string body)
        :node_(node),buffer_(buffer),body_(std::move(body)) {}

    void subscribe(const std::string& image,const std::string& info) {
        const double height=node_.declare_parameter<double>("depth_required_clearance_m",0.);
        if(height>0 && std::isfinite(height)) clearance_=height;
        const auto envelope=node_.declare_parameter<std::vector<double>>("terrain_capability",std::vector<double>{});
        if (envelope.size()==4 && std::all_of(envelope.begin(),envelope.end(),
                [](double v){return std::isfinite(v) && v>0;})) {
            capability=depth::Capability{envelope[0],envelope[1],envelope[2],envelope[3]};
            clearance_=capability->height;
        } else if (on_frame) {
            RCLCPP_WARN(node_.get_logger(),"No calibrated terrain envelope, traversability unknown");
        }
        auto qos=rclcpp::SensorDataQoS();
        auto images=node_.create_subscription<Image>(image,qos,[this](Image::ConstSharedPtr msg){
            receive(image_,std::move(msg));
        });
        infos_=node_.create_subscription<Info>(info,qos,[this](Info::ConstSharedPtr msg){
            receive(info_,std::move(msg));
        });
        images_=std::move(images);
    }
    void reset() {
        poses.clear();
        window.reset();
        epoch_start=0;
        if (on_reset) {
            try { on_reset(); }
            catch (const std::exception& e) {
                RCLCPP_WARN(node_.get_logger(),"Skipped terrain epoch notice: %s",e.what());
            }
        }
        latest_=0;
        image_.clear();
        info_.clear();
    }
    void observe(depth::Time t,std::optional<depth::Pose> pose,bool continuous) {
        if(t<=latest_) return;
        if(!continuous && latest_) {
            reset();
            epoch_start=t;
        }
        poses.add(t,pose);
        latest_=t;
        consume();
    }
};
}
