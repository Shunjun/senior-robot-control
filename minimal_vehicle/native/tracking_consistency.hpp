#pragma once
#include "geometry_tracker.hpp"
#include "local_wall_fit.hpp"

namespace minimal_vehicle::native {

enum class TrackingResult { unknown, clear_only, consistent, conflict, lost };

struct TrackingDecision {
    TrackingResult result;
    std::optional<AnchorPose2D> anchor{};

    bool writable() const {
        return result == TrackingResult::consistent || result == TrackingResult::clear_only;
    }
};

// Only mutually consistent fits on three distinct circles may change the
// private odometry bridge. Compare both transforms at the current body, so
// motion between scans and distance from the odometry origin do not matter.
class LocalConfirmation {
    AnchorPose2D first_{};
    std::uint64_t stamp_ = 0, circle_ = 0, graph_ = 0;
    std::string source_;
    unsigned count_ = 0;

public:
    unsigned add(AnchorPose2D anchor, Point body, std::uint64_t stamp, std::uint64_t circle,
                 std::uint64_t graph, const std::string& source) {
        const double c = std::cos(anchor.yaw) - std::cos(first_.yaw);
        const double s = std::sin(anchor.yaw) - std::sin(first_.yaw);
        const double dx = anchor.translation.x - first_.translation.x + c * body.x - s * body.y;
        const double dy = anchor.translation.y - first_.translation.y + s * body.x + c * body.y;
        // One 3 cm cell at the body and about one cell at 4 m for yaw.
        if (!count_ || count_ == 3 || graph != graph_ || source != source_ || circle <= circle_ ||
            stamp <= stamp_ || stamp - stamp_ > 500'000'000 || std::hypot(dx, dy) > .03 ||
            std::hypot(c, s) > .008) {
            count_ = 0;
            first_ = anchor;
        }
        stamp_ = stamp;
        circle_ = circle;
        graph_ = graph;
        source_ = source;
        return ++count_;
    }
};

class TrackingConsistency {
    unsigned conflicts_ = 0;
    std::uint64_t first_ = 0, last_ = 0, circle_ = 0;
    bool suspect_ = false;
    LocalFitMetrics metrics_{};

public:
    const LocalFitMetrics& metrics() const noexcept { return metrics_; }

    TrackingDecision observe(const FixedGrid& grid, double resolution, AnchorPose2D pose,
                             Point body, const std::vector<GeometryBeam>& rays,
                             std::uint64_t stamp, std::uint64_t circle);
};

inline TrackingDecision TrackingConsistency::observe(
    const FixedGrid& grid, double resolution, AnchorPose2D pose, Point body,
    const std::vector<GeometryBeam>& rays, std::uint64_t stamp, std::uint64_t circle) {
    metrics_ = {};
    LocalSurfaceView view(grid, resolution, metrics_);
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    const auto project = [&](Point p) {
        return Point{pose.translation.x + c * p.x - s * p.y, pose.translation.y + s * p.x + c * p.y};
    };
    const Point centre = project(body);
    unsigned hits = 0, conflicts = 0;
    bool has_clear = false;
    LocalWallFit fit(resolution, metrics_);
    double xx = 0, xy = 0, yy = 0;
    double sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0;
    for (const auto& ray : rays) {
        if (ray.kind == BeamKind::clear) has_clear = true;
        if (ray.kind != BeamKind::hit) continue;
        const auto p = project(*ray.endpoint_odom);
        ++hits;
        const auto observation = view.observe(p);
        if (observation.match) fit.add(p, centre, *observation.match, ray.position_error_m.value_or(0));
        if (!observation.conflict) continue;
        ++conflicts;
        const double dx = p.x - centre.x, dy = p.y - centre.y, d = dx * dx + dy * dy;
        if (d > 0) { xx += dx * dx / d; xy += dx * dy / d; yy += dy * dy / d; }
        sx += dx; sy += dy; sxx += dx * dx; sxy += dx * dy; syy += dy * dy;
    }
    if (!hits) return {has_clear && !suspect_ ? TrackingResult::clear_only : TrackingResult::unknown};
    // The 12 cm wall tolerance is for loss detection. Even a smaller
    // coherent offset can duplicate walls if the SDK skips registration.
    const bool severe = conflicts >= 24 && 2 * conflicts > hits;
    // Retain the existing two-thirds coverage gate only for overriding a
    // severe conflict. A sparse match must never mask sustained loss.
    const auto correction = severe && metrics_.pairs * 3 < hits * 2ULL
        ? std::nullopt : fit.solve(pose, body, centre);
    suspect_ = severe || (correction && correction->crosses_cells);
    if (correction) {
        conflicts_ = 0;
        return {suspect_ ? TrackingResult::conflict : TrackingResult::consistent, correction->anchor};
    }
    if (!severe) {
        conflicts_ = 0;
        return {TrackingResult::consistent};
    }
    // Broad disagreement in measured free space, across independent bearings.
    // A short occlusion is neutral. Never join votes across a half-second gap.
    // A single wide wall can span many bearings. Require at least 10 cm
    // of scatter transverse to the best line through the conflicting hits.
    sxx -= sx * sx / conflicts; sxy -= sx * sy / conflicts; syy -= sy * sy / conflicts;
    const double minor = (sxx + syy - std::hypot(sxx - syy, 2 * sxy)) * .5;
    if (xx * yy - xy * xy < .08 * conflicts * conflicts || minor < .01 * conflicts)
        return {TrackingResult::conflict};
    if (conflicts_ && (stamp <= last_ || circle <= circle_)) return {TrackingResult::conflict};
    if (!conflicts_ || stamp - last_ > 500'000'000) {
        first_ = stamp;
        conflicts_ = 0;
    }
    last_ = stamp;
    circle_ = circle;
    if (++conflicts_ >= 3 && stamp - first_ >= 200'000'000) return {TrackingResult::lost};
    return {TrackingResult::conflict};
}
}  // namespace minimal_vehicle::native
