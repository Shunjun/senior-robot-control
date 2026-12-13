#include "lidar_ekf.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>

namespace minimal_vehicle::telemetry {
namespace {
constexpr double degree = 3.141592653589793 / 180;
constexpr int64_t fresh = 300000000;
constexpr int64_t second = 1000000000;
constexpr size_t max_samples = 4096;  // Also bound the one-second queues under clock stalls.
constexpr int64_t settling = 500000000;
constexpr double gyro_variance = 1e-5;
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

bool stationary(const Rates& rates) {
    return std::hypot(rates.vx, rates.vy) < stationary_speed &&
           std::abs(rates.wz) < stationary_turn;
}

bool Stillness::suppress(double residual, bool stationary) {
    if (!stationary || std::abs(residual) >= .5*degree) active_ = false;
    else if (std::abs(residual) <= .3*degree) active_ = true;
    return active_;
}

void StationaryBias::interrupt() {
    quiet = false;
    duration_ = 0;
    sum_ = 0;
}

void StationaryBias::observe(int64_t duration, double mean, double low, double high) {
    low_ = duration_ ? std::min(low_, low) : low;
    high_ = duration_ ? std::max(high_, high) : high;
    // Compare variation, never absolute offset. Use the existing gyro noise
    // scale for the allowed spread within one settling window.
    if (high_-low_ > std::sqrt(gyro_variance)) {
        interrupt();
        return;
    }
    sum_ += duration*mean;
    duration_ += duration;
    if (duration_ < settling) return;
    // imu_tools-style stationary mean tracking. Seed directly, then smooth
    // in confirmed stationary time only. Each window is consumed once.
    const double gain = initialized_ ? -std::expm1(-double(duration_)/settling) : 1.;
    value += gain*(sum_/duration_-value);
    const double dt = duration_*1e-9;
    variance = (1-gain)*(1-gain)*(variance+2e-9*dt)+gain*gain*1e-6/dt;
    initialized_ = quiet = true;
    duration_ = 0;
    sum_ = 0;
}

void LidarEkf::missing() {
    bias_.interrupt();
    gate_.suppress(0, false);
}

void LidarEkf::wheel(int64_t stamp, double vx, double vy, double wz) {
    if (stamp <= std::max(wheel_stamp_, wheel_veto_)) return;
    wheels_still_ = std::hypot(vx, vy) <= stationary_speed && std::abs(wz) < stationary_turn;
    if (!wheels_still_) {
        wheel_veto_ = stamp;
        missing();
    }
    if (!std::isfinite(vx) || !std::isfinite(vy)) return;
    wheel_stamp_ = stamp;
    vx_ = vx;
    vy_ = vy;
}

void LidarEkf::record_pose(double dt) {
    ++version_;
    const double time = static_cast<double>(stamp_/1e9L);
    // Keep only this gyro interval's independent input noise. A scan correction
    // replaces the pose at the same stamp without adding another process step.
    PoseSample node{time, {pose.x, pose.y, pose.yaw},
                    (twist_cov[0]+twist_cov[4])*dt*dt, twist_cov[8]*dt*dt};
    if (!trajectory_.empty() && trajectory_.back().time == time) {
        // Distinct ns can also round to the same ROS double at Unix epoch magnitude.
        node.translation_variance += trajectory_.back().translation_variance;
        node.turn_variance += trajectory_.back().turn_variance;
        trajectory_.pop_back();
    }
    trajectory_.push_back(node);
    while (trajectory_.size() > max_samples ||
           (trajectory_.size() > 1 && trajectory_[1].time < time-1.))
        trajectory_.pop_front();
}

namespace {
// Walk away from the reference in either direction. Use path length for the
// yaw-to-translation Jacobian so curves cannot cancel uncertainty. This is
// an RMS estimate, not a deterministic bound. The sensor arm is added only
// in deskew, after propagating motion of the body origin.
struct RelativeNoise {
    double position = 0, yaw = 0, cross = 0;

    void advance(double distance, double translation_variance, double turn_variance) {
        // Midpoint integration: lateral error += d*(prior yaw + half the turn noise).
        position += translation_variance + 2*distance*cross +
                    distance*distance*(yaw + .25*turn_variance);
        cross += distance*(yaw + .5*turn_variance);
        yaw += turn_variance;
    }
};
}

std::optional<deskew::Prediction> LidarEkf::freeze_prediction(
        double oldest, double latest, std::optional<double> reference) const {
    const double end = reference.value_or(latest);
    if (!std::isfinite(oldest) || !std::isfinite(latest) || !(oldest <= end && end <= latest) ||
        trajectory_.empty() || trajectory_.back().time < latest ||
        stamp_ < std::llround(latest*1e9L)) return std::nullopt;
    const auto before = [](const auto& point, double t) { return point.time < t; };
    auto first = std::lower_bound(trajectory_.begin(), trajectory_.end(), oldest, before);
    if (first != trajectory_.begin() && first->time > oldest) --first;
    const auto last = std::lower_bound(first, trajectory_.end(), latest, before);
    deskew::Prediction frozen{version_, {}, end};
    auto& points = frozen.points;
    points.reserve(last-first+2);
    for (auto it = first; it <= last; ++it) points.push_back({it->time, it->pose});
    const auto anchor = deskew::sample(frozen, end);
    if (!anchor) return frozen;  // No reference coverage: all beams remain unknown.

    const auto pivot = std::lower_bound(points.begin(), points.end(), end, before);
    const auto split = pivot - points.begin();
    // Reference may split a gyro interval. Scale its velocity noise by the
    // actual fraction of dt on each side; never charge the other side.
    const auto propagate = [&](std::ptrdiff_t begin, std::ptrdiff_t stop, int step) {
        RelativeNoise noise;
        auto previous = *anchor;
        for (auto i = begin; i != stop; i += step) {
            auto& point = points[i];
            if (point.time == end) continue;
            // Each interval stores its noise on the later gyro node.
            const auto later = first + i + (step < 0 ? 1 : 0);
            const double fraction = std::abs(point.time-previous.time) /
                                    (later->time-std::prev(later)->time);
            noise.advance(std::hypot(point.pose.x-previous.pose.x, point.pose.y-previous.pose.y),
                          later->translation_variance*fraction*fraction,
                          later->turn_variance*fraction*fraction);
            point.position_uncertainty = std::sqrt(noise.position);
            point.yaw_uncertainty = std::sqrt(noise.yaw);
            previous = point;
        }
    };
    propagate(split-1, -1, -1);
    propagate(split, points.end()-points.begin(), 1);
    if (pivot->time != end) points.insert(pivot, *anchor);
    return frozen;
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
    const bool stopped = stamp-previous <= fresh && aligned && wheels_still_ &&
                         previous >= wheel_veto_;
    if (!stopped || stamp-last_scan_ > fresh) missing();
    const double residual = raw-bias_.value;
    const bool suppress = gate_.suppress(residual, bias_.quiet);
    const bool wheel_valid = wheel_stamp_ && std::abs(stamp-wheel_stamp_) <= second;
    rates = {wheel_valid ? vx_ : 0, wheel_valid ? vy_ : 0, suppress ? 0 : residual};
    // Initial noise values for offline evaluation. Missing wheels carry no precision.
    const double linear = aligned ? .0025 : (wheel_valid ? .04 : 1.);
    twist_cov = {linear, 0, 0, 0, linear, 0, 0, 0, gyro_variance+bias_.variance};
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
    record_pose(dt);
    return true;
}

bool LidarEkf::scan(const ScanMotion& scan, std::optional<Pose> raw_delta) {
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
    double low = INFINITY, high = -INFINITY;
    bool stopped = raw_delta && scan.start >= wheel_veto_ && stationary(scan.rates) &&
                   stationary({raw_delta->x/dt, raw_delta->y/dt, raw_delta->yaw/dt});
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
            low = std::min(low, p.raw);
            high = std::max(high, p.raw);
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
    // Shared endpoints prevent a second pose update. The adjacent gyro
    // intervals are disjoint in time and both contribute to the bias.
    const bool update_pose = scan.start > weighted_end_;
    if (update_pose) {
        const std::array<double, 3> residual{scan.rates.vx-mean.vx, scan.rates.vy-mean.vy,
                                            scan.rates.wz-mean.wz};
        if (!correct(pose, covariance, cross, innovation, residual)) {
            missing();
            return false;
        }
        record_pose();
        weighted_end_ = scan.end;
    }
    if (!stopped || scan.start < prior) missing();
    else bias_.observe(scan.end-scan.start, raw, low, high);
    return update_pose;
}
}
