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

// Modified 2026: N10Plus UART scan-only node with single-owner reconnect loop.
#include <array>
#include <chrono>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include "lslidar_driver/n10plus_parser.hpp"
#include "lslidar_driver/scan_builder.hpp"
#include "lslidar_driver/serial_port.hpp"
#include "lslidar_driver/deskew/beam_timing.hpp"
#include "lslidar_driver/timed_sweep_ros.hpp"

namespace {
using Clock = std::chrono::steady_clock;

bool wait_until(Clock::time_point deadline) {
    while (rclcpp::ok() && Clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return rclcpp::ok();
}

lslidar_driver::ScanConfig parameters(const rclcpp::Node::SharedPtr& node) {
    //Compatible: existing WHEELTEC launch configuration selects this family/model.
    const auto type = node->declare_parameter<std::string>("lidar_type", "X10");
    const auto model = node->declare_parameter<std::string>("lidar_model", "N10Plus");
    if (type != "X10" || model != "N10Plus") {
        throw std::invalid_argument("this package supports only X10 / N10Plus UART");
    }
    lslidar_driver::ScanConfig config;
    config.frame_id = node->declare_parameter<std::string>("frame_id", "laser");
    config.min_range = node->declare_parameter<double>("min_range", 0.15);
    config.max_range = node->declare_parameter<double>("max_range", 50.0);
    config.frequency = node->declare_parameter<int>("N10Plus_hz", 10);
    config.high_precision = node->declare_parameter<bool>("use_high_precision", false);
    config.first_point_time = node->declare_parameter<bool>("use_first_point_time", false);
    config.disable_min = node->declare_parameter<std::vector<std::int64_t>>("angle_disable_min", {0});
    config.disable_max = node->declare_parameter<std::vector<std::int64_t>>("angle_disable_max", {0});
    const auto frame = node->declare_parameter<std::string>("body_filter_frame", "");
    const auto geometry = node->declare_parameter<std::vector<double>>("body_filter", std::vector<double>{});
    if (!frame.empty() && frame == config.frame_id)
        config.body_filter = lslidar_driver::BodyFilter::from_parameters(geometry);
    //Compatible: standalone drivers and older profiles have no measured installation.
    if (!config.body_filter)
        RCLCPP_WARN(node->get_logger(),
                    "Body filter unavailable: missing dimensions or invalid installation for frame %s; "
                    "preserving original scans", config.frame_id.c_str());
    return config;
}

void run(const rclcpp::Node::SharedPtr& node) {
    const auto config = parameters(node);
    lslidar_driver::ScanBuilder builder(config);
    // Process-start identity plus monotonic counters avoids reconnect identity reuse.
    lslidar_driver::deskew::BeamTiming timing(
        "n10plus:" + std::to_string(std::chrono::system_clock::now().time_since_epoch().count()),
        config.frequency, config.min_range, config.max_range);
    auto timed_publisher = node->create_publisher<lslidar_msgs::msg::TimedSweep>(
        node->declare_parameter<std::string>("timed_sweep_topic", "/lidar/timed_sweep"), rclcpp::SensorDataQoS());
    const auto alias = node->declare_parameter<std::string>("serial_port", "/dev/wheeltec_lidar");
    if (alias.empty()) throw std::invalid_argument("serial_port must name an N10Plus UART device");
    const auto topic = node->declare_parameter<std::string>("laserscan_topic", "/scan");
    const bool publish_scan = node->declare_parameter<bool>("publish_scan", true);
    auto publisher = node->create_publisher<sensor_msgs::msg::LaserScan>(topic, 10);
    lslidar_driver::SerialPort serial(alias);
    lslidar_driver::N10PlusParser parser;
    std::array<unsigned char, 1024> input{};
    bool connected = false;
    auto retry_at = Clock::now();

    while (rclcpp::ok()) {
        if (!connected) {
            if (!wait_until(retry_at)) break;
            int error = 0;
            connected = serial.open(error);
            if (!connected) {
                RCLCPP_WARN(node->get_logger(), "open %s: %s; retry in 1s", alias.c_str(), std::strerror(error));
                retry_at = Clock::now() + std::chrono::seconds(1);
                continue;
            }
            RCLCPP_INFO(node->get_logger(), "opened N10Plus UART %s at 460800 baud", alias.c_str());
        }

        const auto result = serial.read(input.data(), input.size());
        if (result.status == lslidar_driver::ReadStatus::disconnected) {
            serial.close();
            connected = false;
            parser.reset();
            builder.reset();
            timing.reset();
            retry_at = Clock::now() + std::chrono::seconds(1);
            RCLCPP_WARN(node->get_logger(), "disconnected %s: %s; retry in 1s", alias.c_str(), std::strerror(result.error));
            continue;
        }
        if (result.status == lslidar_driver::ReadStatus::idle) continue;
        for (std::size_t i = 0; i < result.size && rclcpp::ok(); ++i) {
            const auto packet = parser.push(input[i]);
            if (!packet) continue;
            const double received = node->get_clock()->now().seconds();
            auto scan = builder.accept(*packet, received);
            // Synchronous publication: no old-connection task can outlive reset or fd close.
            if (scan && publish_scan && rclcpp::ok()) publisher->publish(std::move(*scan));
            auto timed = timing.accept(packet->data, received);
            if (timed) {
                timed_publisher->publish(lslidar_driver::timed_message(*timed, config));
            }
        }
    }
    serial.close();
}
}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("lslidar_driver_node");
    int result = 0;
    try {
        run(node);
    } catch (const std::exception& error) {
        RCLCPP_ERROR(node->get_logger(), "%s", error.what());
        result = 1;
    }
    node.reset();
    if (rclcpp::ok()) rclcpp::shutdown();
    return result;
}
