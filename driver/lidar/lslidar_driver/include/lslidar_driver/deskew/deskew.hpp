#pragma once
#include "beam_timing.hpp"
#include <algorithm>
#include <memory>

namespace lslidar_driver::deskew {
struct Pose { double x = 0, y = 0, yaw = 0; };
struct PredictionPoint {
    double time = 0;
    Pose pose;
    double position_uncertainty = 0, yaw_uncertainty = 0;
};
struct Prediction {
    std::uint64_t version = 0;
    // Caller supplies a frozen prediction made BEFORE this sweep's measurement update.
    std::vector<PredictionPoint> points;
    // When set, point errors already describe motion relative to this time.
    // They grow monotonically away from the reference on either side.
    std::optional<double> relative_to = std::nullopt;
};
struct CompensatedBeam {
    Beam raw;
    State state = State::unknown;
    Pose origin, endpoint;
    bool geometry_valid = false;
    double position_uncertainty = 0, yaw_uncertainty = 0;
};
struct Result {
    std::string source;
    std::uint64_t circle = 0, prediction_version = 0;
    double reference_time = 0;
    std::vector<CompensatedBeam> beams;
};
inline bool finite(const Pose& p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.yaw);
}
inline Pose compose(const Pose& a, const Pose& b) {
    const double c = std::cos(a.yaw), s = std::sin(a.yaw);
    return {a.x + c*b.x - s*b.y, a.y + s*b.x + c*b.y, a.yaw + b.yaw};
}
inline std::optional<PredictionPoint> sample(const Prediction& p, double t) {
    if (!std::isfinite(t) || p.points.empty() || t < p.points.front().time || t > p.points.back().time)
        return std::nullopt;
    auto next = std::lower_bound(p.points.begin(), p.points.end(), t,
        [](const auto& point, double time) { return point.time < time; });
    if (next->time == t) return *next;
    const auto& a = *(next - 1);
    const double f = (t - a.time) / (next->time - a.time);
    const double yaw_delta = std::remainder(next->pose.yaw - a.pose.yaw, 2 * 3.14159265358979323846);
    const auto error = [&](double left, double right) {
        // Interpolated relative pose error is bounded in RMS by the weighted
        // sum of endpoint RMS values, including within a split gyro interval.
        if (p.relative_to) return (1-f)*left + f*right;
        //Compatible: standalone predictions with marginal pose errors.
        return std::max(left, right);
    };
    return PredictionPoint{t, {a.pose.x + f*(next->pose.x-a.pose.x),
        a.pose.y + f*(next->pose.y-a.pose.y), a.pose.yaw + f*yaw_delta},
        error(a.position_uncertainty, next->position_uncertainty),
        error(a.yaw_uncertainty, next->yaw_uncertainty)};
}
// TimedSweep decode preserves CLEAR verbatim. Require both source echoes
// before giving either a geometric extent. No synthetic range enters raw_mm.
inline double beam_range(const Sweep& sweep, std::size_t i) {
    const auto& beam = sweep.beams[i];
    if (beam.state == State::hit) return beam.raw_mm * .001;
    if (beam.state != State::clear || (beam.echo != 0 && beam.echo != 1) ||
        (beam.echo == 1 && i == 0)) return 0;
    const auto first = i - beam.echo;
    return first + 1 < sweep.beams.size() &&
        clear_pair(sweep.beams[first], sweep.beams[first+1], sweep.end_time) ? inferred_range_m : 0;
}

// Pure result, shared as const by every consumer; no EKF or mapping ownership here.
inline std::shared_ptr<const Result> compensate(const Sweep& sweep, const Prediction& prediction,
                                               const Pose& body_from_sensor) {
    if (!finite(body_from_sensor)) throw std::invalid_argument("invalid extrinsic");
    if (prediction.relative_to && *prediction.relative_to != sweep.end_time)
        throw std::invalid_argument("prediction error reference differs from sweep end");
    double previous = -INFINITY;
    std::vector<double> distance_prefix{0}, yaw_prefix{0};
    double marginal_position = 0, marginal_yaw = 0;
    for (const auto& p : prediction.points) {
        if (!std::isfinite(p.time) || p.time <= previous || !finite(p.pose) ||
            !std::isfinite(p.position_uncertainty) || p.position_uncertainty < 0 ||
            !std::isfinite(p.yaw_uncertainty) || p.yaw_uncertainty < 0)
            throw std::invalid_argument("invalid frozen prediction");
        if (previous != -INFINITY) {
            const auto& before = prediction.points[distance_prefix.size()-1];
            distance_prefix.push_back(distance_prefix.back() + std::hypot(
                p.pose.x-before.pose.x, p.pose.y-before.pose.y));
            yaw_prefix.push_back(yaw_prefix.back() + std::abs(std::remainder(
                p.pose.yaw-before.pose.yaw, 2*3.14159265358979323846)));
        }
        if (!prediction.relative_to) {
            //Compatible: legacy marginal errors include both uncertain poses.
            marginal_position = std::max(marginal_position, 2*p.position_uncertainty);
            marginal_yaw = std::max(marginal_yaw, 2*p.yaw_uncertainty);
        }
        previous = p.time;
    }
    // Arc-length prefix queries bound excursions without rescanning trajectory
    // history per beam. Prediction interpolation is piecewise linear/shortest yaw.
    const auto path_at = [&](const std::vector<double>& prefix, double t) {
        auto next = std::lower_bound(prediction.points.begin(), prediction.points.end(), t,
            [](const auto& point, double time) { return point.time < time; });
        const auto i = static_cast<std::size_t>(next - prediction.points.begin());
        if (next->time == t) return prefix[i];
        const double f = (t-prediction.points[i-1].time)/(next->time-prediction.points[i-1].time);
        return prefix[i-1] + f*(prefix[i]-prefix[i-1]);
    };
    auto result = std::make_shared<Result>();
    result->source = sweep.source; result->circle = sweep.circle;
    result->prediction_version = prediction.version; result->reference_time = sweep.end_time;
    const auto reference = sample(prediction, sweep.end_time);
    for (std::size_t i = 0; i < sweep.beams.size(); ++i) {
        const auto& beam = sweep.beams[i];
        CompensatedBeam out; out.raw = beam;
        // Acquisition precedes packet reception. The estimated latency allowance
        // extends into history; the latest possible time is reception, not an
        // invented symmetric future pose. Require all of that observed interval.
        const auto at = sample(prediction, beam.time);
        const double oldest = beam.time - beam.time_uncertainty;
        const double latest = beam.received_at;
        const auto early = sample(prediction, oldest);
        const auto late = sample(prediction, latest);
        const bool covered = beam.time_uncertainty >= 0 && std::isfinite(beam.time_uncertainty) &&
            latest >= beam.time && early && late;
        const double range = beam_range(sweep, i);
        if (reference && at && covered && range > 0 && std::isfinite(beam.angle)) {
            const auto& r = reference->pose;
            const Pose inverse{-std::cos(r.yaw)*r.x-std::sin(r.yaw)*r.y,
                                std::sin(r.yaw)*r.x-std::cos(r.yaw)*r.y, -r.yaw};
            out.origin = compose(compose(inverse, at->pose), body_from_sensor);
            out.endpoint = compose(out.origin, {range*std::cos(beam.angle),
                                               range*std::sin(beam.angle), 0});
            out.state = beam.state; out.geometry_valid = true;
            const double motion_position = path_at(distance_prefix, latest) - path_at(distance_prefix, oldest);
            const double motion_yaw = path_at(yaw_prefix, latest) - path_at(yaw_prefix, oldest);
            // Either end of the acquisition interval may be farther from
            // the reference. The common world pose has already cancelled.
            const double position_error = prediction.relative_to
                ? std::max(early->position_uncertainty, late->position_uncertainty) : marginal_position;
            const double yaw_error = prediction.relative_to
                ? std::max(early->yaw_uncertainty, late->yaw_uncertainty) : marginal_yaw;
            out.yaw_uncertainty = yaw_error + motion_yaw;
            out.position_uncertainty = position_error +
                motion_position + (std::hypot(body_from_sensor.x, body_from_sensor.y) +
                range) * out.yaw_uncertainty;
        }
        result->beams.push_back(out);
    }
    return result;
}
}  // namespace lslidar_driver::deskew
