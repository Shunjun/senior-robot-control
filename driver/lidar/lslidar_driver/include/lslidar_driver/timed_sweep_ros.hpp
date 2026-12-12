#pragma once
#include "lslidar_driver/deskew/beam_timing.hpp"
#include "lslidar_driver/scan_builder.hpp"
#include <algorithm>
#include <lslidar_msgs/msg/timed_sweep.hpp>

namespace lslidar_driver {
inline lslidar_msgs::msg::TimedSweep timed_message(const deskew::Sweep& sweep, const ScanConfig& config) {
    lslidar_msgs::msg::TimedSweep message;
    message.source = sweep.source; message.circle = sweep.circle;
    message.frame_id = config.frame_id; message.end_time = sweep.end_time;
    const auto normalize = [](std::int64_t v) { return (v % 36000 + 36000) % 36000; };
    bool masks_enabled = true;
    for (std::size_t i = 0; i < config.disable_min.size(); ++i) {
        //Compatible: any equal vendor mask pair disables the entire mask list.
        if (normalize(config.disable_min[i]) == normalize(config.disable_max[i])) masks_enabled = false;
    }
    message.projection_bins = scan_geometry(config.frequency, config.high_precision).bins;
    message.beams.reserve(sweep.beams.size());
    for (const auto& beam : sweep.beams) {
        lslidar_msgs::msg::TimedBeam output;
        output.packet = beam.packet; output.group = beam.group; output.echo = beam.echo;
        output.start_angle = beam.start_angle; output.end_angle = beam.end_angle;
        output.raw_mm = beam.raw_mm; output.intensity = beam.intensity;
        output.angle = beam.angle; output.received_at = beam.received_at;
        output.time = beam.time; output.time_uncertainty = beam.time_uncertainty;
        output.state = static_cast<std::uint8_t>(beam.state);
        const int angle = static_cast<int>(std::lround(-beam.angle * 18000 / 3.14159265358979323846));
        for (std::size_t mask = 0; masks_enabled && mask < config.disable_min.size(); ++mask) {
            const auto lo = normalize(config.disable_min[mask]), hi = normalize(config.disable_max[mask]);
            if (lo == hi) break;
            if ((lo < hi && angle >= lo && angle < hi) ||
                (lo > hi && (angle >= lo || angle < hi))) output.state = 0;
        }
        message.beams.push_back(output);
    }
    return message;
}
}  // namespace lslidar_driver
