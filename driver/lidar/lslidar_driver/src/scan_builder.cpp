/******************************************************************************
 * This file is part of lslidar_driver.
 *
 * Copyright 2022 LeiShen Intelligent Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/

// Derived from lslidar_x10_driver.cpp; modified 2026 for N10Plus scan-only use.
#include "lslidar_driver/scan_builder.hpp"
#include "lslidar_driver/deskew/beam_timing.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include <rclcpp/time.hpp>

namespace lslidar_driver {
namespace {
constexpr float degrees_to_radians = 0.017453f;
int normalized(std::int64_t angle) { return (angle % 36000 + 36000) % 36000; }
}

ScanBuilder::ScanBuilder(ScanConfig config)
    : config_(std::move(config)), geometry_(scan_geometry(config_.frequency, config_.high_precision)) {
    if (!std::isfinite(config_.min_range) || !std::isfinite(config_.max_range) ||
        config_.min_range < 0 || config_.max_range < config_.min_range ||
        config_.disable_min.size() != config_.disable_max.size()) {
        throw std::invalid_argument("invalid N10Plus range, frequency [6,12], or angle arrays");
    }
    for (std::size_t i = 0; i < config_.disable_min.size(); ++i) {
        const int start = normalized(config_.disable_min[i]);
        const int end = normalized(config_.disable_max[i]);
        if (start == end) {
            //Compatible: the vendor treats an equal pair as disabling all masks.
            disabled_.clear();
            break;
        }
        if (end < start) {
            disabled_.emplace_back(start, 36000);
            disabled_.emplace_back(0, end);
        } else {
            disabled_.emplace_back(start, end);
        }
    }
    for (int angle = 0; angle < 36000; ++angle) {
        const float radians = static_cast<float>(angle) * 0.01f * degrees_to_radians;
        sin_[angle] = std::sin(radians);
        cos_[angle] = std::cos(radians);
    }
}

void ScanBuilder::reset() {
    sweep_.clear();
    last_azimuth_.reset();
    synchronized_ = false;
    last_packet_time_ = 0;
}

bool ScanBuilder::valid(const Point& point) const {
    if (!(point.distance >= config_.min_range && point.distance <= config_.max_range)) return false;
    return std::none_of(disabled_.begin(), disabled_.end(), [&](const auto& range) {
        return point.azimuth >= range.first && point.azimuth < range.second;
    });
}

std::optional<sensor_msgs::msg::LaserScan> ScanBuilder::accept(
    const lslidar_msgs::msg::LslidarPacket& packet, double received_at) {
    const auto& data = packet.data;
    const int start = ((data[5] << 8) + data[6]) % 36000;
    const int end = ((data[105] << 8) + data[106]) % 36000;
    const int interval = end >= start ? end - start : end + 36000 - start;
    const float increment = static_cast<float>(interval) / 15;
    std::optional<sensor_msgs::msg::LaserScan> completed;
    for (int group = 0; group < 16; ++group) {
        const int angle = (start + static_cast<int>(increment * group)) % 36000;
        // Classify at the same physical bearing as TimedSweep. Preserve the
        // original scan rounding for wrap detection, masks and vendor bins.
        const auto bearing = deskew::bearing(deskew::group_angle(start, end, group));
        for (int echo = 0; echo < 2; ++echo) {
            const int index = group * 2 + echo;
            if (last_azimuth_ && std::abs(angle - *last_azimuth_) > 35000) {
                const int offset = config_.first_point_time ? 1 : 0;
                double stamp = received_at;
                if (last_packet_time_ > 1e-6) {
                    stamp -= (received_at - last_packet_time_) * (32 - (index + offset)) / 32;
                }
                if (synchronized_ && sweep_.size() >= 50) completed = project(std::max(0.0, stamp));
                sweep_.clear();
                synchronized_ = true;
            }
            last_azimuth_ = angle;
            if (!synchronized_) continue;
            const int position = 7 + group * 6 + echo * 3;
            const auto mm = static_cast<std::uint16_t>((data[position] << 8) | data[position + 1]);
            Point point{angle, mm * 0.001f, static_cast<float>(data[position + 2]), false};
            if (!valid(point) || (config_.body_filter && !mm)) continue;
            // Keep the original complete-circle threshold even for a fully occluded scan.
            point.self = config_.body_filter && config_.body_filter->contains(bearing, mm);
            sweep_.push_back(point);
        }
    }
    // No time from the discarded startup half-sweep enters the first complete sweep.
    if (synchronized_) last_packet_time_ = received_at;
    return completed;
}

sensor_msgs::msg::LaserScan ScanBuilder::project(double stamp) const {
    sensor_msgs::msg::LaserScan scan;
    scan.header.frame_id = config_.frame_id;
    scan.header.stamp = rclcpp::Time(static_cast<std::int64_t>(stamp * 1000000000LL));
    scan.angle_min = -ScanGeometry::pi;
    scan.angle_max = ScanGeometry::pi;
    scan.angle_increment = geometry_.increment;
    scan.range_min = config_.min_range;
    scan.range_max = config_.max_range;
    //Compatible: 5.1.1 leaves both timing increments zero and stamps the sweep end.
    scan.time_increment = 0.0;
    scan.scan_time = 0.0;
    const auto count = geometry_.bins;
    scan.ranges.assign(count, std::numeric_limits<float>::infinity());
    scan.intensities.assign(count, std::numeric_limits<float>::quiet_NaN());
    for (const auto& point : sweep_) {
        const float x = point.distance * cos_[point.azimuth];
        const float y = point.distance * sin_[point.azimuth];
        const double range = std::hypot(static_cast<double>(x), static_cast<double>(y));
        // Self hits have passed the raw range check. Rounding at a range
        // boundary must not change an unknown direction into an empty bin.
        if (!point.self && (range < config_.min_range || range > config_.max_range)) continue;
        //Compatible: retain the vendor's sign, float Cartesian conversion and bin rounding.
        const double angle = std::atan2(-static_cast<double>(y), static_cast<double>(x));
        if (angle < scan.angle_min || angle > scan.angle_max) continue;
        const auto index = static_cast<std::size_t>((angle - scan.angle_min) / std::abs(scan.angle_increment));
        if (index >= count) continue;
        if (point.self) {
            // A hidden bin is unknown. Never overwrite a different external echo.
            if (std::isinf(scan.ranges[index]))
                scan.ranges[index] = std::numeric_limits<float>::quiet_NaN();
        } else if (!std::isfinite(scan.ranges[index]) || range < scan.ranges[index]) {
            scan.ranges[index] = range;
            scan.intensities[index] = point.intensity;
        }
    }
    return scan;
}

}  // namespace lslidar_driver
