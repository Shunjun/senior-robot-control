#pragma once

#include "senior_motion_estimation/scan_matcher.hpp"
#include <array>
#include <chrono>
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
struct ImuYaw {
    std::int64_t stamp_ns;
    double rad;
};

// Display-only integral of accepted body gyro rates, relative to this process's first sample.
class DisplayYaw {
    using Time = std::chrono::steady_clock::time_point;
public:
    void observe(std::int64_t stamp_ns, double wz, Time received);
    void rewind_clock() { yaw_.stamp_ns = 0; }
    std::optional<ImuYaw> read(std::int64_t now_ns, Time now) const;
private:
    ImuYaw yaw_{};
    Time received_{};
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
    std::optional<ImuYaw> imu_yaw;
};
// Installation transforms are formula inputs, obtained from the existing TF tree.
Rates body_rates(const Pose& sensor_delta, const Pose& body_from_sensor, double dt);
Rates body_rates(const Pose& sensor_delta, const Pose& body_from_sensor_start,
                 const Pose& body_from_sensor_end, double dt);
// Quaternion order is x,y,z,w; world_from_body = world_from_imu * inverse(body_from_imu).
Attitude body_attitude(std::int64_t stamp, std::string frame,
                       const std::array<double, 4>& world_from_imu,
                       const std::array<double, 4>& body_from_imu);
std::string encode(const Sample& sample);
}
