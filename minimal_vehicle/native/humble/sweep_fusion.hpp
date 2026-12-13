#pragma once
#include "lidar_ekf.hpp"
#include <lslidar_driver/scan_builder_geometry.hpp>
#include <limits>

namespace minimal_vehicle::telemetry {
namespace sm = senior_motion_estimation::scan_matching;

// Keep the actual endpoints selected by the regular projection. Reconstructing
// them at the bin centers can shift their bearings by half a bin.
struct BodyHit {
    double x = 0, y = 0;
    bool valid = false;
};
using HitBins = std::vector<BodyHit>;

inline size_t bearing_bin(double x, double y, const sm::LaserScan& scan) {
    const auto index = std::lround((std::atan2(y, x)-scan.angle_min)/scan.angle_increment);
    return index % scan.ranges.size();
}

// Quantize once to the float fields of the downstream body LaserScan.
inline sm::LaserScan project_hits(const deskew::Result& result, uint16_t bins,
                                  HitBins* selected = nullptr) {
    if (!lslidar_driver::supported_projection_bins(bins))
        throw std::invalid_argument("invalid N10Plus projection size");
    constexpr double pi = 3.141592653589793;
    sm::LaserScan scan;
    if (selected) selected->assign(bins, {});
    scan.angle_min = static_cast<float>(-pi);
    scan.angle_increment = static_cast<float>(2*pi/bins);
    scan.range_min = 0;
    scan.range_max = 100;  // Body range can exceed the original sensor range.
    scan.ranges.assign(bins, std::numeric_limits<double>::quiet_NaN());
    for (const auto& b : result.beams) {
        if (!b.geometry_valid || b.state != deskew::State::hit || !b.raw.raw_mm) continue;
        const auto& p = b.endpoint;
        const float range = std::hypot(p.x, p.y);
        if (!(range > 0 && range <= scan.range_max)) continue;
        const auto index = bearing_bin(p.x, p.y, scan);
        auto& bucket = scan.ranges[index];
        if (!std::isfinite(bucket) || range < bucket) {
            bucket = range;
            if (selected)
                (*selected)[index] = {p.x, p.y, range <= sm::MatcherLimits{}.range_limit};
        }
    }
    return scan;
}

// Body endpoints at acquisition, independent of the gyro-driven deskew.
inline HitBins raw_hits(const deskew::Result& result, const deskew::Pose& mount,
                        const sm::LaserScan& scan) {
    HitBins hits(scan.ranges.size());
    for (const auto& b : result.beams) {
        if (!b.geometry_valid || b.state != deskew::State::hit || !b.raw.raw_mm) continue;
        const double angle = mount.yaw+b.raw.angle, range = b.raw.raw_mm*.001;
        const double x = mount.x+range*std::cos(angle), y = mount.y+range*std::sin(angle);
        const double r = std::hypot(x, y);
        if (!(r > 0 && r <= sm::MatcherLimits{}.range_limit)) continue;
        auto& hit = hits[bearing_bin(x, y, scan)];
        if (!hit.valid || r*r < hit.x*hit.x+hit.y*hit.y) hit = {x, y, true};
    }
    return hits;
}

struct LocalFit {
    Pose offset;
    double gain, noise;
};

// One point-to-line step with fixed bearing associations. An unobservable
// system is distinct from a measured zero displacement.
inline std::optional<LocalFit> local_fit(const HitBins& previous, const HitBins& current,
                                         const sm::LaserScan& scan, const Pose& delta) {
    const sm::MatcherLimits limits;
    const size_t n = current.size();
    if (previous.size() != n || scan.ranges.size() != n || n < 5) return std::nullopt;
    const double c = std::cos(delta.yaw), s = std::sin(delta.yaw);
    double xx = 0, xy = 0, yy = 0, xr = 0, yr = 0, rr = 0;
    double xe = 0, ye = 0, re = 0, ee = 0;
    unsigned rays = 0, used = 0;
    for (const auto& p : current) {
        if (!p.valid) continue;
        ++rays;
        const double rx = c*p.x-s*p.y, ry = s*p.x+c*p.y;
        const double x = delta.x+rx, y = delta.y+ry;
        const auto i = bearing_bin(x, y, scan);
        const auto& center = previous[i];
        if (!center.valid || std::hypot(x-center.x, y-center.y) > 2*limits.max_residual) continue;
        const auto& a = previous[(i+n-2)%n];
        const auto& b = previous[(i+2)%n];
        if (!a.valid || !b.valid) continue;
        const double length = std::hypot(b.x-a.x, b.y-a.y);
        if (length < .03 || length > .5) continue;
        const double nx = (a.y-b.y)/length, ny = (b.x-a.x)/length;
        // Reject missing rays, depth edges and corners before using a normal.
        const auto on_line = [&](const BodyHit& q) {
            return q.valid && std::abs(nx*(q.x-a.x)+ny*(q.y-a.y)) <= .02;
        };
        if (!on_line(center) || !on_line(previous[(i+n-1)%n]) || !on_line(previous[(i+1)%n]))
            continue;
        const double error = nx*(center.x-x)+ny*(center.y-y);
        if (std::abs(error) > limits.max_residual) continue;
        const double rotation = ny*rx-nx*ry;
        xx += nx*nx; xy += nx*ny; yy += ny*ny;
        xr += nx*rotation; yr += ny*rotation; rr += rotation*rotation;
        xe += nx*error; ye += ny*error; re += rotation*error; ee += error*error;
        ++used;
    }
    if (used < limits.min_rays || used < rays*limits.min_inlier_fraction) return std::nullopt;
    // Eliminate both translation components, as in LocalMatcher::observable.
    // A small lateral offset must not be interpreted as angular motion.
    const double det = xx*yy-xy*xy;
    if (det <= 0 || .5*(xx+yy-std::hypot(xx-yy, 2*xy)) < used*limits.min_translation_observability)
        return std::nullopt;
    const double tx = (yy*xe-xy*ye)/det, ty = (xx*ye-xy*xe)/det;
    const double info = rr-(yy*xr*xr-2*xy*xr*yr+xx*yr*yr)/det;
    if (info < used*limits.min_yaw_observability) return std::nullopt;
    const double correction = (re-xr*tx-yr*ty)/info;
    const double gain = correction*correction*info;
    const double remaining = std::max(0., ee-xe*tx-ye*ty-gain);
    return LocalFit{{tx-correction*(yy*xr-xy*yr)/det,
                     ty-correction*(xx*yr-xy*xr)/det, correction}, gain, remaining/(used-3)};
}

inline double yaw_residual(const HitBins& previous, const HitBins& current,
                           const sm::LaserScan& scan, const Pose& delta) {
    const auto fit = local_fit(previous, current, scan, delta);
    if (!fit) return 0;
    const double correction = fit->offset.yaw;
    // Only resolve local quantization (at most two fine angular steps).
    // Demand an improvement over the translation-only residual above the
    // local scatter; otherwise keep the original observation unchanged.
    constexpr double fine_step = .005;  // LocalMatcher::update_impl fine CorrelateScan
    if (std::abs(correction) > 2*fine_step || fit->gain <= 9*fit->noise) return 0;
    return correction;
}

struct SweepWindow {
    double oldest, latest;
    int64_t end_ns;
    uint16_t bins;
};

inline std::optional<SweepWindow> window(const deskew::Sweep& sweep, uint16_t bins) {
    if (!lslidar_driver::supported_projection_bins(bins)) return std::nullopt;
    // Positive ROS stamps only: zero would request latest TF.
    if (sweep.source.empty() || !sweep.circle || !(sweep.end_time >= 1e-9 &&
        sweep.end_time < 2147483648.)) return std::nullopt;
    SweepWindow w{sweep.end_time, sweep.end_time, std::llround(sweep.end_time*1e9L), bins};
    for (const auto& b : sweep.beams) {
        const double oldest = b.time-b.time_uncertainty;
        if (!std::isfinite(oldest) || !std::isfinite(b.received_at) ||
            b.time_uncertainty < 0 || b.received_at < b.time) continue;
        w.oldest = std::min(w.oldest, oldest);
        w.latest = std::max(w.latest, b.received_at);
    }
    return w;
}

// DDS supplies ordered samples from one driver. Serial reconnects retain
// source and circle counter. A driver restart begins a new sequence.
class SweepOrder {
public:
    // The driver keeps its identity counters even after a ROS clock rewind.
    void rewind_clock() { end_ = 0; }

    bool accept(const deskew::Sweep& sweep, int64_t stamp) {
        if (stamp <= end_ || (source_ == sweep.source && sweep.circle <= circle_)) return false;
        if (source_ != sweep.source) {
            if (std::find(retired_.begin(), retired_.end(), sweep.source) != retired_.end())
                return false;
            if (!source_.empty()) retired_.push_back(source_);
            if (retired_.size() > 16) retired_.pop_front();
        }
        source_ = sweep.source;
        circle_ = sweep.circle;
        end_ = stamp;
        return true;
    }
private:
    std::deque<std::string> retired_;
    std::string source_;
    uint64_t circle_ = 0;
    int64_t end_ = 0;
};

struct FusedSweep {
    std::shared_ptr<const deskew::Result> result;
    sm::LaserScan projection;
    sm::MatchResult match;
    std::optional<ScanMotion> motion;
};

class SweepFusion {
public:
    // Called by a single owner on the FIFO head. A pending sweep has no
    // matcher side effects, even when retried on every IMU callback.
    template<class Matcher, class Compensate = decltype(&deskew::compensate)>
    std::optional<FusedSweep> process(LidarEkf& filter, Matcher& matcher,
            const deskew::Sweep& sweep, SweepWindow w, const deskew::Pose& mount,
            Compensate compensate = deskew::compensate) {
        const auto prediction = filter.freeze_prediction(w.oldest, w.latest, sweep.end_time);
        if (!prediction) return std::nullopt;
        const auto result = compensate(sweep, *prediction, mount);
        HitBins hits;
        auto projection = project_hits(*result, w.bins, &hits);
        if (source_ != sweep.source || bins_ != w.bins ||
            mount_.x != mount.x || mount_.y != mount.y || mount_.yaw != mount.yaw) {
            matcher.reset();
            previous_.reset();
            source_ = sweep.source;
            bins_ = w.bins;
            mount_ = mount;
        }
        if (!previous_) origin_ = w.end_ns;
        projection.stamp = (w.end_ns-origin_)*1e-9;
        auto match = matcher.update(projection);
        std::optional<ScanMotion> motion;
        HitBins raw;
        if (match.valid || match.reason == "initializing") raw = raw_hits(*result, mount, projection);
        if (match.valid && previous_) {
            // The virtual sensor IS the body. Only the SE(2) logarithm and
            // interval scaling contribute to the covariance Jacobian.
            auto delta = match.sensor_delta;
            auto covariance = match.covariance;
            const double correction = yaw_residual(previous_hits_, hits, projection, delta);
            // Same evidence, not a second observation. Retain the full relative
            // covariance and allow for the angular discrepancy before the log.
            if (covariance[8]+correction*correction <= sm::MatcherLimits{}.max_variance) {
                delta.yaw += correction;
                covariance[8] += correction*correction;
            }
            motion = observation(*previous_, w.end_ns, delta, {}, {}, covariance);
            // Test zero directly. A zero Karto grid step or a rejected
            // sub-grid correction alone cannot establish stillness.
            const auto fit = stationary(motion->rates)
                ? local_fit(previous_raw_, raw, projection, {}) : std::nullopt;
            filter.scan(*motion, fit ? std::optional<Pose>(fit->offset) : std::nullopt);
        } else {
            filter.missing();
        }
        if (match.valid || match.reason == "initializing") {
            previous_ = w.end_ns;
            previous_hits_ = std::move(hits);
            previous_raw_ = std::move(raw);
        } else {
            previous_.reset();
            previous_hits_.clear();
        }
        return FusedSweep{result, std::move(projection), std::move(match), motion};
    }
private:
    std::string source_;
    uint16_t bins_ = 0;
    deskew::Pose mount_;
    int64_t origin_ = 0;
    std::optional<int64_t> previous_;
    HitBins previous_hits_, previous_raw_;
};
}
