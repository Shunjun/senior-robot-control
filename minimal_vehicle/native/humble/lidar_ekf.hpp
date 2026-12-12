#pragma once
#include "vehicle_telemetry.hpp"
#include <deque>
#include <lslidar_driver/deskew/deskew.hpp>

namespace minimal_vehicle::telemetry {
namespace deskew = lslidar_driver::deskew;
using Covariance = std::array<double, 9>;
struct ScanMotion {
    int64_t start, end;
    Rates rates;
    Covariance cov;
};
ScanMotion observation(int64_t start, int64_t end, Pose delta, Pose from, Pose to,
                       const Covariance& covariance);

class Stillness {
public:
    bool suppress(double residual, bool stationary);
private:
    bool active_ = false;
};

class LidarEkf {
public:
    void wheel(int64_t stamp, double vx, double vy);
    bool gyro(int64_t stamp, double raw);
    bool scan(const ScanMotion&);
    void missing();
    // ROS seconds, same domain as TimedSweep. Missing older samples remain unknown.
    // The reference defaults to the window end for sweeps with no later receipts.
    std::optional<deskew::Prediction> freeze_prediction(
        double oldest, double latest, std::optional<double> reference = std::nullopt) const;
    double bias() const { return bias_; }
    Pose pose{};
    Rates rates{};
    Covariance covariance{};
    Covariance twist_cov{};
private:
    struct Prediction {
        int64_t start, end;
        Rates rates;
        double raw;
        bool stopped;
        double dx, dy, heading;
        std::array<double, 3> variance;
    };
    struct PoseSample {
        double time;
        deskew::Pose pose;
        double translation_variance, turn_variance;
    };
    void record_pose(double dt = 0);
    std::deque<Prediction> history_;
    std::deque<PoseSample> trajectory_;
    uint64_t version_ = 0;
    int64_t stamp_ = 0, wheel_stamp_ = 0, last_scan_ = 0, weighted_end_ = -1, quiet_since_ = 0;
    double vx_ = 0, vy_ = 0, bias_ = 0, bias_variance_ = 1e-6;
    Stillness gate_;
};
}
