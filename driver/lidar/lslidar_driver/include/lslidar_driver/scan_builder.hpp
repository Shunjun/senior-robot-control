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

// Modified 2026: N10Plus scan-only assembly without PCL or asynchronous publication.
#pragma once

#include "lslidar_driver/body_filter.hpp"
#include "lslidar_driver/scan_builder_geometry.hpp"
#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <lslidar_msgs/msg/lslidar_packet.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

namespace lslidar_driver {

struct ScanConfig {
    std::string frame_id = "laser";
    double min_range = 0.15;
    double max_range = 50.0;
    int frequency = 10;
    bool high_precision = false;
    bool first_point_time = false;
    std::vector<std::int64_t> disable_min{0};
    std::vector<std::int64_t> disable_max{0};
    std::optional<BodyFilter> body_filter;
};

class ScanBuilder {
public:
    explicit ScanBuilder(ScanConfig config);
    void reset();
    std::optional<sensor_msgs::msg::LaserScan> accept(
        const lslidar_msgs::msg::LslidarPacket& packet, double received_at);

private:
    struct Point { int azimuth; float distance; float intensity; bool self; };
    bool valid(const Point& point) const;
    sensor_msgs::msg::LaserScan project(double stamp) const;

    ScanConfig config_;
    std::array<float, 36000> sin_{};
    std::array<float, 36000> cos_{};
    std::vector<std::pair<int, int>> disabled_;
    std::vector<Point> sweep_;
    ScanGeometry geometry_;
    std::optional<int> last_azimuth_;
    bool synchronized_ = false;
    double last_packet_time_ = 0;
};

}  // namespace lslidar_driver
