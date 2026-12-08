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

// Modified 2026: N10Plus-only, bounded reads and explicit disconnect ownership.
#pragma once

#include <cstddef>
#include <string>

namespace lslidar_driver {

enum class ReadStatus { data, idle, disconnected };

struct ReadResult {
    ReadStatus status;
    std::size_t size = 0;
    int error = 0;
};

// Only the polling loop owns this object. No callback may close or replace its fd.
class SerialPort {
public:
    explicit SerialPort(std::string alias);
    ~SerialPort();
    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    bool open(int& error);
    void close();
    ReadResult read(unsigned char* buffer, std::size_t capacity);

private:
    std::string alias_;
    int fd_ = -1;
};

}  // namespace lslidar_driver
