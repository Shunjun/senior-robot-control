#pragma once

#include "geometry_tracker.hpp"
#include <cmath>
#include <stdexcept>

namespace minimal_vehicle::native {

// Keep both echoes in the journal. For evidence each firing contributes at
// most one ray. An unlocated near return also blocks the farther return.
template<class Sweep, class ToOdom>
std::vector<GeometryBeam> sweep_geometry(const Sweep& sweep, ToOdom to_odom) {
    const auto& raw = sweep.raw.beams;
    if (raw.empty() || raw.size() != sweep.beams.size() || raw.size() > 32800)
        throw std::invalid_argument("unpaired sweep geometry");
    std::vector<GeometryBeam> output;
    output.reserve(raw.size()/2 + 1);
    for (std::size_t i = 0; i < raw.size();) {
        const auto start = i;
        auto selected = raw.size();
        while (i < raw.size() && raw[i].packet == raw[start].packet && raw[i].group == raw[start].group) {
            const auto& r = raw[i];
            const auto& b = sweep.beams[i];
            if (r.group >= 16 || (i && (r.packet < raw[i-1].packet ||
                (r.packet == raw[i-1].packet && r.group < raw[i-1].group))) ||
                r.echo > 1 || (i != start && r.echo <= raw[i-1].echo) ||
                r.state > r.CLEAR || (b.geometry_valid && b.state != r.state))
                throw std::invalid_argument("invalid echo pair");
            if (r.state == r.HIT && (selected == raw.size() || raw[selected].state != r.HIT || r.raw_mm < raw[selected].raw_mm))
                selected = i;
            else if (r.state == r.CLEAR && selected == raw.size() && b.geometry_valid && r.raw_mm)
                selected = i;
            ++i;
        }
        if (selected == raw.size()) {
            output.push_back({start, BeamKind::invalid, {}, std::nullopt});
            continue;
        }
        const auto& b = sweep.beams[selected];
        const auto& r = raw[selected];
        const auto range = std::hypot(b.endpoint_x-b.origin_x, b.endpoint_y-b.origin_y);
        if (!b.geometry_valid || !r.raw_mm || !std::isfinite(range) ||
            !std::isfinite(r.angle) || !std::isfinite(r.time) || !std::isfinite(r.received_at) ||
            !std::isfinite(r.time_uncertainty) || r.time_uncertainty < 0 || r.received_at < r.time ||
            std::abs(range-r.raw_mm*.001) > 1e-6 || !std::isfinite(b.origin_yaw) ||
            !std::isfinite(b.position_uncertainty) || b.position_uncertainty < 0 ||
            !std::isfinite(b.yaw_uncertainty) || b.yaw_uncertainty < 0) {
            output.push_back({selected, BeamKind::invalid, {}, std::nullopt});
            continue;
        }
        const auto kind = r.state == r.HIT ? BeamKind::hit : BeamKind::clear;
        output.push_back({selected, kind, to_odom(b.origin_x, b.origin_y),
                          to_odom(b.endpoint_x, b.endpoint_y), b.position_uncertainty});
    }
    return output;
}
}  // namespace minimal_vehicle::native
