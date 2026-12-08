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

// Derived from lsiosr.cpp and lslidar_x10_driver.cpp; modified 2026 for stream framing.
#include "lslidar_driver/n10plus_parser.hpp"

#include <algorithm>
#include <cstdint>

namespace lslidar_driver {

void N10PlusParser::reset() { size_ = 0; }

std::optional<lslidar_msgs::msg::LslidarPacket> N10PlusParser::push(unsigned char byte) {
    if (size_ == 0 && byte != 0xA5) return std::nullopt;
    bytes_[size_++] = byte;
    if (size_ == 2 && bytes_[1] != 0x5A) {
        bytes_[0] = byte;
        size_ = byte == 0xA5 ? 1 : 0;
        return std::nullopt;
    }
    if (size_ < packet_size) return std::nullopt;
    std::uint8_t sum = 0;
    for (std::size_t i = 0; i < packet_size - 1; ++i) sum += bytes_[i];
    if (sum == bytes_.back()) {
        lslidar_msgs::msg::LslidarPacket packet;
        std::copy(bytes_.begin(), bytes_.end(), packet.data.begin());
        reset();
        return packet;
    }
    // Preserve a possible following header inside the failed frame.
    std::size_t next = 1;
    while (next < packet_size && !(bytes_[next] == 0xA5 &&
           (next + 1 == packet_size || bytes_[next + 1] == 0x5A))) ++next;
    const auto retained = packet_size - next;
    for (std::size_t i = 0; i < retained; ++i) bytes_[i] = bytes_[next + i];
    size_ = retained;
    return std::nullopt;
}

}  // namespace lslidar_driver
