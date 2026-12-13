#pragma once

#include "geometry_tracker.hpp"
#if __has_include(<lslidar_driver/deskew/beam_timing.hpp>)
#include <lslidar_driver/deskew/beam_timing.hpp>
#else
//Compatible: standalone native replay builds without the ament include path.
#include "../../driver/lidar/lslidar_driver/include/lslidar_driver/deskew/beam_timing.hpp"
#endif
#include <cmath>
#include <stdexcept>

namespace minimal_vehicle::native {

// v3 stores both compensated echoes. They must describe the same firing,
// including the direction and uncertainty of its inferred endpoint.
template<class Sweep>
bool valid_clear_geometry(const Sweep& sweep, std::size_t first) {
    const auto& raw = sweep.raw.beams;
    if (!lslidar_driver::deskew::clear_pair(raw[first], raw[first+1], sweep.raw.end_time)) return false;
    const auto& a = sweep.beams[first];
    const auto& b = sweep.beams[first+1];
    const auto theta = a.origin_yaw + raw[first].angle;
    constexpr auto range = lslidar_driver::deskew::inferred_range_m;
    return a.geometry_valid && b.geometry_valid &&
        a.origin_x == b.origin_x && a.origin_y == b.origin_y && a.origin_yaw == b.origin_yaw &&
        a.endpoint_x == b.endpoint_x && a.endpoint_y == b.endpoint_y &&
        a.position_uncertainty == b.position_uncertainty && a.yaw_uncertainty == b.yaw_uncertainty &&
        a.position_uncertainty >= range * a.yaw_uncertainty &&
        std::hypot(a.endpoint_x-a.origin_x-range*std::cos(theta),
                   a.endpoint_y-a.origin_y-range*std::sin(theta)) <= 1e-6;
}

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
            if (r.state == r.HIT && (selected == raw.size() || r.raw_mm < raw[selected].raw_mm))
                selected = i;
            ++i;
        }
        if (selected == raw.size() && i-start == 2 && valid_clear_geometry(sweep, start))
            selected = start;
        if (selected == raw.size()) {
            output.push_back({start, BeamKind::invalid, {}, std::nullopt});
            continue;
        }
        const auto& b = sweep.beams[selected];
        const auto& r = raw[selected];
        const auto range = std::hypot(b.endpoint_x-b.origin_x, b.endpoint_y-b.origin_y);
        const auto expected = r.state == r.HIT ? r.raw_mm*.001 : lslidar_driver::deskew::inferred_range_m;
        if (!b.geometry_valid || expected <= 0 || !std::isfinite(range) ||
            !std::isfinite(r.angle) || !std::isfinite(r.time) || !std::isfinite(r.received_at) ||
            !std::isfinite(r.time_uncertainty) || r.time_uncertainty < 0 || r.received_at < r.time ||
            std::abs(range-expected) > 1e-6 || !std::isfinite(b.origin_yaw) ||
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
