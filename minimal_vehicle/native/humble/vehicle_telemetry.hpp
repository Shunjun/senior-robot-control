#pragma once

#include "senior_motion_estimation/scan_matcher.hpp"
#include <array>
#include <cstdint>
#include <optional>
#include <string>

namespace minimal_vehicle::telemetry {
using Pose = senior_motion_estimation::scan_matching::Pose;
struct Rates { double vx, vy, wz; };
struct Attitude {
    std::int64_t stamp_ns;
    std::string frame;
    double pitch, roll;
};
struct Sample {
    std::string source_id;
    std::uint64_t sequence = 0;
    std::string body_frame = "base_footprint";
    std::int64_t end_ns = 0;
    std::optional<std::int64_t> start_ns;
    bool valid = false;
    std::string reason;
    std::optional<Rates> rates;
    std::optional<Attitude> attitude;
};
// Installation transforms are formula inputs, obtained from the existing TF tree.
// 用固定安装位姿将传感器增量转换为车体速度。
Rates body_rates(const Pose& sensor_delta, const Pose& body_from_sensor, double dt);
// 允许两帧安装位姿不同，计算车体平移及转向速率。
Rates body_rates(const Pose& sensor_delta, const Pose& body_from_sensor_start,
                 const Pose& body_from_sensor_end, double dt);
// Quaternion order is x,y,z,w; world_from_body = world_from_imu * inverse(body_from_imu).
// 按安装四元数修正姿态，返回带来源的俯仰和横滚。
Attitude body_attitude(std::int64_t stamp, std::string frame,
                       const std::array<double, 4>& world_from_imu,
                       const std::array<double, 4>& body_from_imu);
// 将一次遥测样本编码为可发布的 JSON。
std::string encode(const Sample& sample);
}
