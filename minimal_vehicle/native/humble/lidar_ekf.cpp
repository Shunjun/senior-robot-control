#include "lidar_ekf.hpp"
#include <algorithm>
#include <cmath>

namespace minimal_vehicle::telemetry {
namespace {
constexpr double degree = 3.141592653589793 / 180;
constexpr int64_t fresh = 300000000;
constexpr int64_t second = 1000000000;
constexpr size_t max_samples = 4096;  // Also bound the one-second queues under clock stalls.
constexpr int64_t settling = 500000000;
constexpr double stationary_speed = .003;
constexpr double stationary_turn = .05*degree;

Covariance transform(const Covariance& j, const Covariance& p) {
    Covariance result{};
    for (int i = 0; i < 3; ++i)
        for (int k = 0; k < 3; ++k)
            for (int a = 0; a < 3; ++a)
                for (int b = 0; b < 3; ++b)
                    result[3*i+k] += j[3*i+a]*p[3*a+b]*j[3*k+b];
    return result;
}

Covariance rotation(double yaw) {
    const double c = std::cos(yaw), s = std::sin(yaw);
    return {c, -s, 0, s, c, 0, 0, 0, 1};
}

void accumulate(Covariance& p, const Covariance& q) {
    for (size_t i = 0; i < p.size(); ++i) p[i] += q[i];
}

bool correct(Pose& pose, Covariance& covariance, Covariance cross,
             Covariance innovation, std::array<double, 3> residual) {
    // Whiten the residual and cross covariance with the same Cholesky
    // factor. The resulting columns give the EKF covariance downdate.
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j <= i; ++j) {
            double value = innovation[3*i+j];
            for (int k = 0; k < j; ++k) value -= innovation[3*i+k]*innovation[3*j+k];
            if (i == j) {
                if (!(value > 0)) {
                    return false;
                }
                innovation[4*i] = std::sqrt(value);
                residual[i] /= innovation[4*i];
                for (int k = 0; k < 3; ++k) cross[3*k+i] /= innovation[4*i];
            } else {
                const double factor = value/innovation[4*j];
                innovation[3*i+j] = factor;
                residual[i] -= factor*residual[j];
                for (int k = 0; k < 3; ++k) cross[3*k+i] -= factor*cross[3*k+j];
            }
        }
    }
    for (int i = 0; i < 3; ++i) {
        pose.x += cross[i]*residual[i];
        pose.y += cross[3+i]*residual[i];
        pose.yaw += cross[6+i]*residual[i];
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k) covariance[3*j+k] -= cross[3*j+i]*cross[3*k+i];
    }
    return true;
}
}

ScanMotion observation(int64_t start, int64_t end, Pose delta, Pose from, Pose to,
                       const Covariance& covariance) {
    // Differentiate the same SE(2) logarithm as display telemetry, including lever arm.
    const double dt = (end-start)*1e-9;
    Covariance j{};
    constexpr double h = 1e-6;
    int i = 0;
    for (auto field : {&Pose::x, &Pose::y, &Pose::yaw}) {
        Pose plus = delta, minus = delta;
        plus.*field += h;
        minus.*field -= h;
        const auto a = body_rates(plus, from, to, dt), b = body_rates(minus, from, to, dt);
        j[i] = (a.vx-b.vx)/(2*h);
        j[i+3] = (a.vy-b.vy)/(2*h);
        j[i+6] = (a.wz-b.wz)/(2*h);
        ++i;
    }
    return {start, end, body_rates(delta, from, to, dt), transform(j, covariance)};
}

bool Stillness::suppress(double residual, bool stationary) {
    if (!stationary || std::abs(residual) >= .5*degree) active_ = false;
    else if (std::abs(residual) <= .3*degree) active_ = true;
    return active_;
}

void LidarEkf::missing() {
    quiet_since_ = 0;
    gate_.suppress(0, false);
}

void LidarEkf::wheel(int64_t stamp, double vx, double vy) {
    if (stamp <= wheel_stamp_ || !std::isfinite(vx) || !std::isfinite(vy)) return;
    wheel_stamp_ = stamp;
    vx_ = vx;
    vy_ = vy;
    if (std::hypot(vx, vy) > stationary_speed) missing();
}

void LidarEkf::record_pose() {
    ++version_;
    const double time = static_cast<double>(stamp_/1e9L);
    // Distinct ns can round to the same ROS double at Unix epoch magnitude.
    if (!trajectory_.empty() && trajectory_.back().time == time) trajectory_.pop_back();
    // RMS pose errors, not physical upper bounds.
    trajectory_.push_back({time, {pose.x, pose.y, pose.yaw},
                           std::sqrt(std::max(0., covariance[0]+covariance[4])),
                           std::sqrt(std::max(0., covariance[8]))});
    while (trajectory_.size() > max_samples ||
           (trajectory_.size() > 1 && trajectory_[1].time < time-1.))
        trajectory_.pop_front();
}

std::optional<deskew::Prediction> LidarEkf::freeze_prediction(double oldest, double latest) const {
    if (!std::isfinite(oldest) || !std::isfinite(latest) || oldest > latest ||
        trajectory_.empty() || trajectory_.back().time < latest ||
        stamp_ < std::llround(latest*1e9L)) return std::nullopt;
    auto first = std::lower_bound(trajectory_.begin(), trajectory_.end(), oldest,
        [](const auto& point, double t) { return point.time < t; });
    if (first != trajectory_.begin()) --first;
    auto last = std::lower_bound(first, trajectory_.end(), latest,
        [](const auto& point, double t) { return point.time < t; });
    return deskew::Prediction{version_, {first, std::next(last)}};
}

bool LidarEkf::gyro(int64_t stamp, double raw) {
    if (stamp <= stamp_ || !std::isfinite(raw)) return false;
    const auto previous = stamp_;
    stamp_ = stamp;
    if (!previous || stamp-previous > second) {
        missing();
        history_.clear();
    }
    const bool aligned = wheel_stamp_ && std::abs(stamp-wheel_stamp_) <= fresh;
    const bool stopped = stamp-previous <= fresh && aligned &&
                         std::hypot(vx_, vy_) <= stationary_speed && std::abs(raw-bias_) < .5*degree;
    if (!stopped || stamp-last_scan_ > fresh) missing();
    const bool quiet = quiet_since_ && last_scan_-quiet_since_ >= settling;
    const bool suppress = gate_.suppress(raw-bias_, quiet);
    const bool wheel_valid = wheel_stamp_ && std::abs(stamp-wheel_stamp_) <= second;
    rates = {wheel_valid ? vx_ : 0, wheel_valid ? vy_ : 0, suppress ? 0 : raw-bias_};
    // Initial noise values for offline evaluation. Missing wheels carry no precision.
    const double linear = aligned ? .0025 : (wheel_valid ? .04 : 1.);
    twist_cov = {linear, 0, 0, 0, linear, 0, 0, 0, 1e-5+bias_variance_};
    // Never interpolate through a gap or the odometry-only fallback of zero wheel speed.
    if (!wheel_valid || !previous || stamp-previous > second) trajectory_.clear();
    if (!previous || stamp-previous > second) {
        record_pose();
        return true;
    }
    const double dt = (stamp-previous)*1e-9;
    const auto r = rotation(pose.yaw+.5*rates.wz*dt);
    const double dx = (r[0]*rates.vx+r[1]*rates.vy)*dt;
    const double dy = (r[3]*rates.vx+r[4]*rates.vy)*dt;
    history_.push_back({previous, stamp, rates, raw, stopped, dx, dy, pose.yaw+.5*rates.wz*dt,
                        {linear, linear, twist_cov[8]}});
    while (history_.size() > max_samples || history_.front().end < stamp-second) history_.pop_front();
    pose.x += dx;
    pose.y += dy;
    pose.yaw += rates.wz*dt;
    covariance = transform({1, 0, -dy, 0, 1, dx, 0, 0, 1}, covariance);
    auto g = r;
    g[2] = -.5*dy;
    g[5] = .5*dx;
    for (auto& value : g) value *= dt;
    accumulate(covariance, transform(g, twist_cov));
    record_pose();
    return true;
}

bool LidarEkf::scan(const ScanMotion& scan) {
    if (scan.end <= last_scan_) return false;
    const auto prior = last_scan_;
    last_scan_ = scan.end;
    if (scan.start < 0 || scan.start >= scan.end || scan.end-scan.start > fresh || history_.empty() ||
       scan.start < history_.front().start || scan.end > stamp_ || stamp_-scan.end > fresh ||
       !std::isfinite(scan.rates.vx+scan.rates.vy+scan.rates.wz) ||
       !std::all_of(scan.cov.begin(), scan.cov.end(), [](double v){return std::isfinite(v); })) {
        missing();
        return false;
    }
    if (prior != scan.start) missing();
    // Compare interval means, never a delayed scan with the latest gyro sample.
    const double dt = (scan.end-scan.start)*1e-9;
    Rates mean{};
    double raw = 0, later_x = 0, later_y = 0;
    bool stopped = std::hypot(scan.rates.vx, scan.rates.vy) < stationary_speed &&
                 std::abs(scan.rates.wz) < stationary_turn;
    Covariance cross{}, innovation = scan.cov;
    // Sum each independent input error once. Transport its Jacobian through
    // later motion to relate current pose to the delayed interval average.
    for (auto it = history_.rbegin(); it != history_.rend(); ++it) {
        const auto& p = *it;
        if (p.end <= scan.start) break;
        if (p.start < scan.end) {
            const auto overlap = std::min(p.end, scan.end)-std::max(p.start, scan.start);
            const double fraction = overlap*1e-9/dt;
            mean.vx += fraction*p.rates.vx;
            mean.vy += fraction*p.rates.vy;
            mean.wz += fraction*p.rates.wz;
            raw += fraction*p.raw;
            stopped = stopped && p.stopped;
            auto g = rotation(p.heading);
            g[2] = -later_y-.5*p.dy;
            g[5] = later_x+.5*p.dx;
            for (int j = 0; j < 3; ++j) {
                const double weight = fraction*p.variance[j];
                innovation[4*j] += fraction*weight;
                for (int i = 0; i < 3; ++i)
                    cross[3*i+j] += g[3*i+j]*(p.end-p.start)*1e-9*weight;
            }
        }
        later_x += p.dx;
        later_y += p.dy;
    }
    if (!stopped) missing();
    else if (!quiet_since_) quiet_since_ = scan.start;
    // Consecutive pairs share a scan. Use every pair for motion veto only.
    if (scan.start <= weighted_end_) return false;
    const std::array<double, 3> residual{scan.rates.vx-mean.vx, scan.rates.vy-mean.vy,
                                        scan.rates.wz-mean.wz};
    if (!correct(pose, covariance, cross, innovation, residual)) {
        missing();
        return false;
    }
    // Store the posterior at its actual gyro time. Already frozen copies stay unchanged.
    record_pose();
    weighted_end_ = scan.end;
    if (stopped && scan.end-quiet_since_ >= settling && std::abs(raw-bias_) <= .3*degree) {
        // Scalar random-walk bias block. No cross gain into bias during motion.
        bias_variance_ += 2e-9*dt;
        const double gain = bias_variance_/(bias_variance_+1e-6/dt);
        bias_ += gain*(raw-bias_);
        bias_variance_ *= 1-gain;
    }
    return true;
}
}
