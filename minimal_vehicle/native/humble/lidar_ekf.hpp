#pragma once
#include "vehicle_telemetry.hpp"
#include <deque>

namespace minimal_vehicle::telemetry {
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
    std::deque<Prediction> history_;
    int64_t stamp_ = 0, wheel_stamp_ = 0, last_scan_ = 0, weighted_end_ = -1, quiet_since_ = 0;
    double vx_ = 0, vy_ = 0, bias_ = 0, bias_variance_ = 1e-6;
    Stillness gate_;
};
}
