#pragma once
#include "lidar_ekf.hpp"
#include "../terrain_beams.hpp"
#include <lslidar_driver/scan_builder_geometry.hpp>
#include <limits>

namespace minimal_vehicle::telemetry {
namespace sm = senior_motion_estimation::scan_matching;

inline size_t bearing_bin(double x, double y, const sm::LaserScan& scan) {
    const auto index = std::lround((std::atan2(y, x)-scan.angle_min)/scan.angle_increment);
    return index % scan.ranges.size();
}

// Quantize once to the float fields of the downstream body LaserScan.
inline sm::LaserScan project_hits(const deskew::Result& result, uint16_t bins,
        const std::vector<BeamDecision>* decisions=nullptr,
        bool BeamDecision::*use=&BeamDecision::match) {
    if (!lslidar_driver::supported_projection_bins(bins))
        throw std::invalid_argument("invalid N10Plus projection size");
    constexpr double pi = 3.141592653589793;
    sm::LaserScan scan;
    scan.angle_min = static_cast<float>(-pi);
    scan.angle_increment = static_cast<float>(2*pi/bins);
    scan.range_min = 0;
    scan.range_max = 100;  // Body range can exceed the original sensor range.
    scan.ranges.assign(bins, std::numeric_limits<double>::quiet_NaN());
    for (size_t i=0; i<result.beams.size(); ++i) {
        if (decisions && !(decisions->at(i).*use)) continue;
        const auto& b=result.beams[i];
        if (!b.geometry_valid || b.state != deskew::State::hit || !b.raw.raw_mm) continue;
        const auto& p = b.endpoint;
        const float range = std::hypot(p.x, p.y);
        if (!(range > 0 && range <= scan.range_max)) continue;
        const auto index = bearing_bin(p.x, p.y, scan);
        auto& bucket = scan.ranges[index];
        if (!std::isfinite(bucket) || range < bucket) bucket = range;
    }
    return scan;
}

inline sm::LaserScan project_obstacles(const deskew::Result& result, uint16_t bins,
                                      const std::vector<BeamDecision>& decisions) {
    return project_hits(result,bins,&decisions,&BeamDecision::obstacle);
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
    std::optional<std::vector<BeamDecision>> decisions;
};

class SweepFusion {
public:
    // Called by a single owner on the FIFO head. A pending sweep has no
    // matcher side effects, even when retried on every IMU callback.
    template<class Matcher, class Compensate = decltype(&deskew::compensate)>
    std::optional<FusedSweep> process(LidarEkf& filter, Matcher& matcher,
            const deskew::Sweep& sweep, SweepWindow w, const deskew::Pose& mount,
            Compensate compensate = deskew::compensate, const TerrainInput* terrain=nullptr) {
        const auto prediction = filter.freeze_prediction(w.oldest, w.latest, sweep.end_time);
        if (!prediction) return std::nullopt;
        std::shared_ptr<const deskew::Result> result;
        std::optional<std::vector<BeamDecision>> decisions;
        if (terrain) {
            auto frozen=classify(sweep,*prediction,*terrain);
            result=std::move(frozen.geometry);
            decisions=std::move(frozen.decisions);
        } else {
            //Compatible: v1 projection and v3 journal remain paired.
            result=compensate(sweep,*prediction,mount);
        }
        auto projection = project_hits(*result,w.bins,decisions ? &*decisions : nullptr);
        const auto installation=terrain ? terrain->mount : depth::Pose{mount.x,mount.y,0,0,0,mount.yaw};
        if (terrain_ != bool(terrain) || mount_.z != installation.z ||
            mount_.roll != installation.roll || mount_.pitch != installation.pitch ||
            source_ != sweep.source || bins_ != w.bins ||
            mount_.x != installation.x || mount_.y != installation.y || mount_.yaw != installation.yaw) {
            matcher.reset();
            previous_.reset();
            source_ = sweep.source;
            bins_ = w.bins;
            mount_ = installation;
            terrain_ = bool(terrain);
        }
        if (!previous_) origin_ = w.end_ns;
        projection.stamp = (w.end_ns-origin_)*1e-9;
        auto match = matcher.update(projection);
        std::optional<ScanMotion> motion;
        if (match.valid && previous_) {
            // The virtual sensor IS the body. Only the SE(2) logarithm and
            // interval scaling contribute to the covariance Jacobian.
            motion = observation(*previous_, w.end_ns, match.sensor_delta, {}, {}, match.covariance);
            filter.scan(*motion);
        } else {
            filter.missing();
        }
        if (match.valid || match.reason == "initializing") {
            previous_ = w.end_ns;
        } else {
            previous_.reset();
        }
        return FusedSweep{result, std::move(projection), std::move(match), motion, std::move(decisions)};
    }
private:
    std::string source_;
    uint16_t bins_ = 0;
    depth::Pose mount_;
    bool terrain_ = false;
    int64_t origin_ = 0;
    std::optional<int64_t> previous_;
};
}
