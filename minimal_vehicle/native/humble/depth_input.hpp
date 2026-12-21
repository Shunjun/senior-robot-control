#pragma once
#include "../depth_image.hpp"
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
    Image::ConstSharedPtr image_;
    Info::ConstSharedPtr info_;
    rclcpp::Subscription<Image>::SharedPtr images_;
    rclcpp::Subscription<Info>::SharedPtr infos_;
    std::optional<double> clearance_;
    depth::Time latest_=0;

    template<class Ptr>
    void receive(Ptr& pending,Ptr incoming) {
        try {
            const auto& stamp=incoming->header.stamp;
            if(stamp.sec<0 || stamp.nanosec>=1000000000u) return;
            const auto time=rclcpp::Time(stamp);
            // Match the telemetry node's ROS clock domain. A future packet
            // must not occupy the only slot indefinitely.
            if(time.nanoseconds()<=window.last_stamp() || time.nanoseconds()>node_.now().nanoseconds()) return;
            if(pending && time<rclcpp::Time(pending->header.stamp)) return;
            pending=std::move(incoming);
            consume();
        } catch(const std::exception& e) {
            RCLCPP_WARN(node_.get_logger(),"Skipped depth input: %s",e.what());
        }
    }

    void consume() {
        if(!image_ || !info_ || !latest_) return;
        const auto& h=image_->header;
        const auto stamp=rclcpp::Time(h.stamp);
        const auto t=stamp.nanoseconds();
        if(t>latest_ || h.stamp!=info_->header.stamp) return;
        auto img=std::move(image_);
        auto cal=std::move(info_);
        if(t<=0 || latest_-t>=depth::history_ns || h.frame_id.empty() ||
           h.frame_id!=cal->header.frame_id || cal->width!=img->width ||
           cal->height!=img->height || (img->encoding!="16UC1" && img->encoding!="32FC1"))
            return;
        const auto pose=poses.at(t);
        if(!pose) return;
        const auto tf=buffer_.lookupTransform(body_,h.frame_id,stamp).transform;
        const auto& q=tf.rotation;
        tf2::Quaternion rot(q.x,q.y,q.z,q.w);
        if(!(rot.length2()>0) || !std::isfinite(rot.length2())) return;
        depth::Pose mount{tf.translation.x,tf.translation.y,tf.translation.z};
        tf2::Matrix3x3(rot).getRPY(mount.roll,mount.pitch,mount.yaw);
        const auto& p=cal->p;
        // depth_topic is rectified in this camera's own optical frame.
        const auto points=depth::decode({p[0],p[5],p[2],p[6]},mount,*pose,img->data,
            img->width,img->height,img->step,img->is_bigendian,img->encoding=="16UC1");
        window.update(t,pose->x,pose->y,points,clearance_);
    }
public:
    depth::History poses;
    depth::Window window;
    DepthInput(rclcpp::Node& node,tf2_ros::Buffer& buffer,std::string body)
        :node_(node),buffer_(buffer),body_(std::move(body)) {}

    void subscribe(const std::string& image,const std::string& info) {
        const double height=node_.declare_parameter<double>("depth_required_clearance_m",0.);
        if(height>0 && std::isfinite(height)) clearance_=height;
        auto qos=rclcpp::SensorDataQoS().keep_last(1);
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
        latest_=0;
        image_.reset();
        info_.reset();
    }
    void observe(depth::Time t,std::optional<depth::Pose> pose,bool continuous) {
        if(t<=latest_) return;
        if(!continuous && latest_) reset();
        poses.add(t,pose);
        latest_=t;
        consume();
    }
};
}
