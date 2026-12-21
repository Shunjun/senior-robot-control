#pragma once

#include "fixed_projection.hpp"
#include "geometry_tracker.hpp"

#include <cmath>
#include <stdexcept>

namespace minimal_vehicle::native {

inline std::optional<AnchorPose2D> map_write_delta(
    AnchorPose2D prior, const std::optional<AnchorPose2D>& fit,
    bool registered, std::uint64_t before, std::uint64_t after) {
    if (registered || before != after || !fit) return std::nullopt;
    // Convert the fitted map pose back into the current logical frame.
    const auto c = std::cos(prior.yaw), s = std::sin(prior.yaw);
    const auto x = fit->translation.x - prior.translation.x;
    const auto y = fit->translation.y - prior.translation.y;
    return AnchorPose2D{{c * x + s * y, c * y - s * x}, fit->yaw - prior.yaw};
}

// The caller owns a write-only copy. Keep each segment rigid, including
// clear beams, so the measured occlusion boundary travels with its origin.
inline void apply_map_write(GeometryScan& scan, AnchorPose2D delta) {
    const auto c = std::cos(delta.yaw), s = std::sin(delta.yaw);
    const auto transform = [&](Point p) {
        Point q{delta.translation.x + c * p.x - s * p.y,
                delta.translation.y + s * p.x + c * p.y};
        if (!std::isfinite(q.x) || !std::isfinite(q.y))
            throw std::invalid_argument("nonfinite map write");
        return q;
    };
    if (scan.depth) for (auto& cell : *scan.depth) cell.odom=transform(cell.odom);
    for (auto& beam : scan.beams) {
        if (beam.prefix) {
            auto& p=*beam.prefix;
            for (auto* end : {&p.free_end,&p.revoke_end,&p.obstacle})
                if (*end) *end=transform(**end);
            beam.origin_odom=transform(beam.origin_odom);
            if (beam.endpoint_odom) beam.endpoint_odom=transform(*beam.endpoint_odom);
            continue;
        }
        if (!beam.endpoint_odom || (beam.kind != BeamKind::hit && beam.kind != BeamKind::clear)) continue;
        beam.origin_odom = transform(beam.origin_odom);
        beam.endpoint_odom = transform(*beam.endpoint_odom);
    }
}

}  // namespace minimal_vehicle::native
