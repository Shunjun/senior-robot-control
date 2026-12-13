#pragma once
#include "lslidar_driver/deskew/beam_timing.hpp"
#include "lslidar_driver/scan_builder.hpp"
#include <lslidar_msgs/msg/timed_sweep.hpp>

namespace lslidar_driver {
inline lslidar_msgs::msg::TimedSweep timed_message(const deskew::Sweep& sweep, const ScanConfig& config) {
    lslidar_msgs::msg::TimedSweep message;
    message.source = sweep.source; message.circle = sweep.circle;
    message.frame_id = config.frame_id; message.end_time = sweep.end_time;
    message.projection_bins = scan_geometry(config.frequency, config.high_precision).bins;
    message.beams.reserve(sweep.beams.size());
    for (const auto& beam : sweep.beams) {
        lslidar_msgs::msg::TimedBeam output;
        output.packet = beam.packet; output.group = beam.group; output.echo = beam.echo;
        output.start_angle = beam.start_angle; output.end_angle = beam.end_angle;
        output.raw_mm = beam.raw_mm; output.intensity = beam.intensity;
        output.angle = beam.angle; output.received_at = beam.received_at;
        output.time = beam.time; output.time_uncertainty = beam.time_uncertainty;
        auto state = deskew::published_state(beam, config.disable_min, config.disable_max);
        if (state == deskew::State::hit && config.body_filter &&
            config.body_filter->contains(beam.angle, beam.raw_mm))
            state = deskew::State::unknown;
        output.state = static_cast<std::uint8_t>(state);
        message.beams.push_back(output);
    }
    return message;
}
}  // namespace lslidar_driver
