#pragma once
#include "fixed_raster.hpp"
#include "geometry_tracker.hpp"
#include <algorithm>
#include <cmath>

namespace minimal_vehicle::native {

enum class TrackingResult { unknown, clear_only, consistent, conflict, lost };

class TrackingConsistency {
public:
    TrackingResult observe(const FixedGrid& grid, double resolution, AnchorPose2D pose,
                           const std::vector<GeometryBeam>& rays);

private:
    unsigned conflicts_ = 0;
};

// Check only the current prediction against the previous display. A hit
// in unknown space can extend the map. Only measured free space contradicts
// a hit, and a stable wall within 12 cm takes precedence over a free pixel.
inline TrackingResult TrackingConsistency::observe(
    const FixedGrid& grid, double resolution, AnchorPose2D pose,
    const std::vector<GeometryBeam>& rays) {
    const auto width = grid.extent.upper.x - grid.extent.lower.x;
    const auto height = grid.extent.upper.y - grid.extent.lower.y;
    const auto radius = static_cast<std::int64_t>(std::ceil(.12 / resolution));
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    unsigned hits = 0, conflicts = 0;
    bool has_clear = false;
    for (const auto& ray : rays) {
        if (ray.kind == BeamKind::clear) has_clear = true;
        if (ray.kind != BeamKind::hit) continue;
        ++hits;
        const auto& p = *ray.endpoint_odom;
        const auto u = (pose.translation.x + c*p.x - s*p.y - grid.origin.x) / resolution;
        const auto v = (pose.translation.y + s*p.x + c*p.y - grid.origin.y) / resolution;
        if (!(u >= 0 && u < width && v >= 0 && v < height)) continue;
        const auto x = static_cast<std::int64_t>(u), y = static_cast<std::int64_t>(v);
        if (grid.pixels[y*width+x] != 1) continue;
        bool wall = false;
        for (auto row = std::max<std::int64_t>(0,y-radius); row <= std::min(height-1,y+radius); ++row) {
            const auto start = grid.pixels.begin() + row*width;
            const auto end = start + std::min(width,x+radius+1);
            if (std::find(start+std::max<std::int64_t>(0,x-radius),end,4) != end) {
                wall = true;
                break;
            }
        }
        if (!wall) ++conflicts;
    }
    // Neither occlusion nor inferred free space can confirm the prediction.
    if (!hits) return has_clear ? TrackingResult::clear_only : TrackingResult::unknown;
    if (conflicts >= 24 && 2*conflicts > hits)
        return ++conflicts_ >= 3 ? TrackingResult::lost : TrackingResult::conflict;
    conflicts_ = 0;
    return TrackingResult::consistent;
}
}  // namespace minimal_vehicle::native
