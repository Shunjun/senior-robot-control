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

// Modified 2026: bounded UART stream framing, N10Plus only.
#pragma once

#include <array>
#include <cstddef>
#include <optional>

#include <lslidar_msgs/msg/lslidar_packet.hpp>

namespace lslidar_driver {

class N10PlusParser {
public:
    static constexpr std::size_t packet_size = 108;
    std::optional<lslidar_msgs::msg::LslidarPacket> push(unsigned char byte);
    void reset();

private:
    std::array<unsigned char, packet_size> bytes_{};
    std::size_t size_ = 0;
};

}  // namespace lslidar_driver
