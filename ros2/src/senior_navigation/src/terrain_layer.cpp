#include "senior_navigation/terrain_navigation.hpp"

#include <mutex>
#include <vector>

#include "lslidar_msgs/msg/terrain_frame.hpp"
#include "lslidar_msgs/msg/terrain_risk.hpp"
#include "lslidar_msgs/msg/terrain_command.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/static_layer.hpp"
#include "nav2_mppi_controller/controller.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace senior_navigation
{
using namespace terrain;
using Risk = lslidar_msgs::msg::TerrainRisk;
using Decision = lslidar_msgs::msg::TerrainCommand;
using Frame = lslidar_msgs::msg::TerrainFrame;
using Map = nav2_costmap_2d::Costmap2D;

class TerrainLayer final : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override
  {
    auto node = node_.lock();
    std::string topic;
    declareParameter("scan_topic", rclcpp::ParameterValue("/terrain/risk"));
    declareParameter("body", rclcpp::ParameterValue("base_link"));
    node->get_parameter(name_ + ".scan_topic", topic);
    node->get_parameter(name_ + ".body", body_);
    declareParameter("obstacle_max_range", rclcpp::ParameterValue(0.0));
    node->get_parameter(name_ + ".obstacle_max_range", range_);
    declareParameter("map_frame", rclcpp::ParameterValue("map"));
    node->get_parameter(name_ + ".map_frame", map_frame_);
    if (layered_costmap_->isRolling()) {
      for (const auto & layer : *layered_costmap_->getPlugins()) {
        static_ = std::dynamic_pointer_cast<nav2_costmap_2d::StaticLayer>(layer);
        if (static_) {break;}
      }
    }
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    const auto qos = rclcpp::SensorDataQoS().keep_last(1);
    auto input = input_;
    auto clock = clock_;
    lidar_ = node->create_subscription<Risk>(topic, qos,
      [input, clock, body = body_](Risk::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(input->mutex);
        const auto now = input->observe(clock);
        const auto & scan = msg->scan;
        const auto & t = scan.header.stamp;
        const int64_t stamp = int64_t(t.sec)*1000000000 + t.nanosec;
        if (t.nanosec >= 1000000000 || !fresh(stamp,now)) {return;}
        if (!msg->epoch_only && (scan.header.frame_id != body ||
          !std::isfinite(scan.angle_min) || !std::isfinite(scan.angle_increment) ||
          !(scan.angle_increment > 0 && scan.range_min >= 0 &&
          scan.range_max > scan.range_min && std::isfinite(scan.range_max)))) {return;}
        const bool same = input->history.matches(msg->source,msg->generation);
        if (!input->history.select(msg->source,msg->generation,stamp)) {return;}
        if (!same) {input->forgetScan();}
        if (msg->epoch_only || stamp <= input->stamp) {return;}
        input->stamp = stamp;
        input->scan = std::move(msg);
      }, options);
    depth_ = node->create_subscription<Frame>("/terrain/live", qos,
      [input, clock](Frame::ConstSharedPtr frame) {
        std::lock_guard<std::mutex> lock(input->mutex);
        const auto now = input->observe(clock);
        const bool same = input->history.matches(frame->source,frame->generation);
        if (input->history.offer(*frame,now) && !same) {input->forgetScan();}
      }, options);
    enabled_ = current_ = true;
  }

  bool isClearable() override {return false;}

  void reset() override
  {
    std::lock_guard<std::mutex> lock(input_->mutex);
    input_->clear();
    // Preserve the rendered world bounds until the next master reset.
  }

  void deactivate() override {reset();}
  void activate() override {reset();}

  // Called with the master mutex held, just like updateCosts.
  bool covered() const {return coverage_;}

  bool unchanged(const Snapshot & live)
  {
    std::lock_guard<std::mutex> lock(input_->mutex);
    const auto now = input_->observe(clock_);
    return input_->stamp == live.lidar && input_->history.at(now) == live.depth;
  }

  Snapshot snapshot(bool for_map = false)
  {
    Risk::ConstSharedPtr observation;
    Snapshot result;
    {
      std::lock_guard<std::mutex> lock(input_->mutex);
      const auto now = input_->observe(clock_);
      result.depth = input_->history.at(now);
      if (!fresh(input_->stamp,now)) {return result;}
      observation = input_->scan;
      result.lidar = input_->stamp;
    }
    const auto & scan = observation->scan;
    if (scan.ranges.empty()) {
      result.lidar = 0;
      return result;
    }
    tf2::Transform transform;
    if (!lookup(body_, result.lidar, transform)) {
      result.lidar = 0;
      return result;
    }
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
      const double d = scan.ranges[i];
      if (!(d > 0 && d >= scan.range_min && d <= scan.range_max)) {continue;}
      if (for_map && range_ > 0 && d > range_) {continue;}
      const double angle = scan.angle_min + i*double(scan.angle_increment);
      const auto v = transform * tf2::Vector3(d*std::cos(angle), d*std::sin(angle), 0);
      if (std::isfinite(v.x()) && std::isfinite(v.y())) {result.hits.push_back({v.x(),v.y()});}
    }
    return result;
  }

  void updateBounds(double, double, double, double * x0, double * y0,
    double * x1, double * y1) override
  {
    auto cycle = snapshot(true);
    overlay_.edges.clear();
    const double r = layered_costmap_->getCostmap()->getResolution();
    auto view = cycle.depth;
    tf2::Transform transform;
    if (view && lookup("odom_combined", view->stamp, transform)) {
      for (const auto & [key, code] : view->cells) {
        if (code != 3 && code != 6) {continue;}
        double x = (view->x + (key & 511) + .5)*cell;
        double y = (view->y + (key >> 9) + .5)*cell;
        const auto v = transform * tf2::Vector3(x,y,0);
        if (!(std::isfinite(v.x()) && std::isfinite(v.y()))) {continue;}
        const Box area({v.x(),v.y(),tf2::getYaw(transform.getRotation())},{cell/2,cell/2});
        intersecting(*layered_costmap_->getCostmap(),area,
          [this](unsigned,unsigned,double wx,double wy) {
            overlay_.edges.push_back({wx,wy});
            return false;
          });
      }
    }
    overlay_.replace(std::move(cycle),r,x0,y0,x1,y1);
  }

  void updateCosts(Map & master, int x0, int y0, int x1, int y1) override
  {
    // StaticLayer has already restored the old rectangle. Never clear its
    // lethal cells or infer free space from a missing hit or from support.
    const auto now = clock_->now().nanoseconds();
    auto mark = [&](Point p) {
        unsigned x,y;
        if (master.worldToMap(p.x,p.y,x,y) && int(x)>=x0 && int(y)>=y0 &&
          int(x)<x1 && int(y)<y1) {master.setCost(x,y,nav2_costmap_2d::LETHAL_OBSTACLE);}
      };
    overlay_.paint(now,mark);
    // A missing transform invalidates this tick's motion proof. Keep
    // ControllerServer responsive to cancellation and the next update.
    coverage_ = !layered_costmap_->isRolling() || coverStatic(master,x0,y0,x1,y1);
    current_ = true;
  }

private:
  // The stock rolling StaticLayer samples only the target centre. Reuse
  // its actual source raster, lifetime and update rectangle, adding only
  // overlapping lethal cells. Never promote its free cells to support.
  bool coverStatic(Map & master,int x0,int y0,int x1,int y1)
  {
    if (!static_) {return false;}
    tf2::Transform to_map;
    try {
      const auto tf = tf_->lookupTransform(map_frame_,layered_costmap_->getGlobalFrameID(),
        tf2::TimePointZero);
      tf2::fromMsg(tf.transform,to_map);
    } catch (const tf2::TransformException &) {return false;}
    const double yaw = tf2::getYaw(to_map.getRotation());
    const double h = master.getResolution()/2;
    std::lock_guard<Map::mutex_t> lock(*static_->getMutex());
    if (!static_->getSizeInCellsX() || !static_->getSizeInCellsY()) {return false;}
    for (int j=y0;j<y1;++j) for (int i=x0;i<x1;++i) {
      if (master.getCost(i,j)==nav2_costmap_2d::LETHAL_OBSTACLE) {continue;}
      double x,y;
      master.mapToWorld(i,j,x,y);
      const auto p=to_map*tf2::Vector3(x,y,0);
      const Box area({p.x(),p.y(),yaw},{h,h});
      if (intersecting(*static_,area,[this](unsigned u,unsigned v,double,double) {
          return static_->getCost(u,v)==nav2_costmap_2d::LETHAL_OBSTACLE;
        })) {master.setCost(i,j,nav2_costmap_2d::LETHAL_OBSTACLE);}
    }
    return true;
  }

  bool lookup(const std::string & source, int64_t stamp, tf2::Transform & result)
  {
    const auto & target = layered_costmap_->getGlobalFrameID();
    if (target == source) {
      result.setIdentity();
      return true;
    }
    try {
      auto transform = tf_->lookupTransform(target, source, rclcpp::Time(stamp,RCL_ROS_TIME));
      tf2::fromMsg(transform.transform,result);
      return true;
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

  struct Input
  {
    std::mutex mutex;
    History history;
    Risk::ConstSharedPtr scan;
    int64_t stamp = 0, last = 0;
    void forgetScan()
    {
      scan.reset();
      stamp = 0;
    }

    void clear()
    {
      history = {};
      forgetScan();
    }

    int64_t observe(const rclcpp::Clock::SharedPtr & clock)
    {
      const auto now = clock->now().nanoseconds();
      if (now < last) {clear();}
      return last = now;
    }
  };

  std::shared_ptr<Input> input_ = std::make_shared<Input>();
  std::string body_,map_frame_;
  std::shared_ptr<nav2_costmap_2d::StaticLayer> static_;
  double range_ = 0;
  rclcpp::Subscription<Risk>::SharedPtr lidar_;
  rclcpp::Subscription<Frame>::SharedPtr depth_;
  Overlay overlay_;
  bool coverage_ = false;
};

class TerrainController final : public nav2_mppi_controller::MPPIController
{
public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, const std::shared_ptr<tf2_ros::Buffer> tf,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map) override
  {
    MPPIController::configure(parent,name,tf,map);
    auto node = parent.lock();
    auto parameter = [&](const std::string & key, auto fallback) {
        const auto full = name + "." + key;
        if (!node->has_parameter(full)) {node->declare_parameter(full, fallback);}
        node->get_parameter(full, fallback);
        return fallback;
      };
    dt_ = parameter("model_dt",0.);
    brake_ = {parameter("linear_brake",0.), parameter("angular_brake",0.),
      parameter("command_timeout",0.)};
    if (!(brake_.linear > 0 && brake_.angular > 0)) {
      RCLCPP_WARN(node->get_logger(), "Missing terrain braking calibration: unchecked axes cannot move");
    }
    checked_ = node->create_publisher<Decision>(parameter("checked_topic",std::string()),1);
    for (const auto & layer : *map->getLayeredCostmap()->getPlugins()) {
      if (auto found = std::dynamic_pointer_cast<TerrainLayer>(layer)) {layer_ = found;}
    }
  }

  void activate() override
  {
    MPPIController::activate();
    checked_->on_activate();
  }

  void deactivate() override
  {
    checked_->on_deactivate();
    MPPIController::deactivate();
  }

  void cleanup() override
  {
    checked_.reset();
    layer_.reset();
    MPPIController::cleanup();
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & speed,
    nav2_core::GoalChecker * goal) override
  {
    auto cmd = MPPIController::computeVelocityCommands(pose,speed,goal);
    Decision decision;
    decision.sequence = ++sequence_;
    decision.issued = clock_->now().nanoseconds();
    try {
      if (layer_ && (cmd.twist.linear.x || cmd.twist.angular.z)) {
        const auto now = decision.issued;
        const auto live = layer_->snapshot();
        if (live.depth && live.lidar && !live.depth->cells.empty() &&
          allowed(pose,speed,cmd,live,now) && layer_->unchanged(live))
        {
          const int64_t until = std::min({live.depth->stamp + age, live.lidar + age,
            now + static_cast<int64_t>(brake_.hold*1e9)});
          if (until > clock_->now().nanoseconds()) {
            decision.source = live.depth->source;
            decision.generation = live.depth->generation;
            decision.lidar_stamp = live.lidar;
            decision.depth_stamp = live.depth->stamp;
            decision.deadline = until;
            decision.twist = cmd.twist;
            checked_->publish(decision);
            return cmd;
          }
        }
      }
      checked_->publish(decision);
    } catch (const std::exception & e) {
      RCLCPP_WARN(logger_, "Could not verify terrain motion: %s", e.what());
    }
    cmd.twist = {};
    return cmd;
  }

private:
  using Command = geometry_msgs::msg::TwistStamped;
  rclcpp_lifecycle::LifecyclePublisher<Decision>::SharedPtr checked_;
  std::shared_ptr<TerrainLayer> layer_;
  uint64_t sequence_ = 0;
  Braking brake_{};

  bool allowed(const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & speed, const Command & cmd, const Snapshot & live, int64_t now)
  {
    // Match the optimizer's parameter-before-master lock order while
    // materializing the final trajectory, including dynamic updates.
    std::lock_guard<std::mutex> parameters(*parameters_handler_->getLock());
    auto * map = costmap_ros_->getCostmap();
    std::lock_guard<Map::mutex_t> lock(*map->getMutex());
    if (!layer_->covered() || pose.header.frame_id != "odom_combined") {return false;}
    Body body{};
    for (const auto & p : costmap_ros_->getRobotFootprint()) {
      body.length = std::max(body.length,std::abs(p.x));
      body.width = std::max(body.width,std::abs(p.y));
    }
    if (!(body.length > 0 && body.width > 0)) {return false;}
    const Pose start{pose.pose.position.x, pose.pose.position.y,
      tf2::getYaw(pose.pose.orientation)};
    const double r = map->getResolution();
    const auto clear = [&](Pose p) {
        if (clock_->now().nanoseconds()-now >= brake_.hold*1e9 ||
          !(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.yaw))) {return false;}
        const Box box(p,body);
        unsigned x0,y0,x1,y1;
        if (!map->worldToMap(p.x-box.dx,p.y-box.dy,x0,y0) ||
          !map->worldToMap(p.x+box.dx,p.y+box.dy,x1,y1)) {return false;}
        for (unsigned y=y0; y<=y1; ++y) {
          for (unsigned x=x0; x<=x1; ++x) {
            if (map->getCost(x,y) != nav2_costmap_2d::LETHAL_OBSTACLE) {continue;}
            double wx,wy;
            map->mapToWorld(x,y,wx,wy);
            if (box.overlaps(wx,wy,r/2)) {return false;}
          }
        }
        for (auto hit : live.hits) {
          if (box.overlaps(hit.x,hit.y,0)) {return false;}
        }
        return supported(*live.depth,start,p,body);
      };
    // Check actual odometry as well as the filtered, selected command.
    // A weighted MPPI command need not coincide with any sampled candidate.
    const Motion chosen{cmd.twist.linear.x,cmd.twist.angular.z};
    if (!stopping(start,chosen,body,brake_,clear) ||
      !stopping(start,{speed.linear.x,speed.angular.z},body,brake_,clear)) {return false;}

    // Inspect the optimizer's actual odom trajectory within the stopping
    // horizon. Farther candidates remain subject to MPPI's footprint critic.
    const double horizon = brake_.hold + std::max(
      chosen.v ? std::abs(chosen.v)/brake_.linear : 0.,
      chosen.w ? std::abs(chosen.w)/brake_.angular : 0.);
    const auto trajectory = optimizer_.getOptimizedTrajectory();
    Pose prev = start;
    for (size_t i=0; i<trajectory.shape()[0] && i*dt_ < horizon; ++i) {
      Pose next{trajectory(i,0),trajectory(i,1),trajectory(i,2)};
      const double dx=next.x-prev.x, dy=next.y-prev.y, angle=yaw_delta(prev.yaw,next.yaw);
      const double length=std::hypot(dx,dy) + std::hypot(body.length,body.width)*std::abs(angle);
      if (!std::isfinite(length)) {return false;}
      const double steps=std::max(1.,std::ceil(length/(cell/2)));
      for (double j=1; j<=steps; ++j) {
        const double t=j/steps;
        if (!clear({prev.x+t*dx,prev.y+t*dy,prev.yaw+t*angle})) {return false;}
      }
      prev=next;
    }
    return true;
  }

  double dt_ = 0;
};
}  // namespace senior_navigation

PLUGINLIB_EXPORT_CLASS(senior_navigation::TerrainLayer, nav2_costmap_2d::Layer)
PLUGINLIB_EXPORT_CLASS(senior_navigation::TerrainController, nav2_core::Controller)
