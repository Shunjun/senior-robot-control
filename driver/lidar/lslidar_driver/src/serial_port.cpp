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

// Derived from lsiosr.cpp, modified 2026 for N10Plus reconnection and bounded I/O.
#include "lslidar_driver/serial_port.hpp"

#include <cerrno>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#include <utility>

namespace lslidar_driver {

SerialPort::SerialPort(std::string alias) : alias_(std::move(alias)) {}
SerialPort::~SerialPort() { close(); }

void SerialPort::close() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

bool SerialPort::open(int& error) {
    close();
    // Resolve the alias on every attempt; an old realpath survives USB re-enumeration.
    fd_ = ::open(alias_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) {
        error = errno;
        return false;
    }
    termios options{};
    bool configured = tcgetattr(fd_, &options) == 0;
    if (configured) {
        cfmakeraw(&options);
        options.c_cflag &= ~(CSIZE | PARENB | CSTOPB | CRTSCTS);
        options.c_cflag |= CS8 | CLOCAL | CREAD;
        options.c_cc[VTIME] = 0;
        options.c_cc[VMIN] = 0;
        configured = cfsetispeed(&options, B460800) == 0 &&
                     cfsetospeed(&options, B460800) == 0 &&
                     tcsetattr(fd_, TCSANOW, &options) == 0 &&
                     tcflush(fd_, TCIOFLUSH) == 0;
    }
    if (!configured) {
        error = errno;
        close();
        return false;
    }
    error = 0;
    return true;
}

ReadResult SerialPort::read(unsigned char* buffer, std::size_t capacity) {
    pollfd descriptor{fd_, POLLIN, 0};
    const int ready = ::poll(&descriptor, 1, 100);
    if (ready < 0) {
        if (errno == EINTR) return {ReadStatus::idle};
        return {ReadStatus::disconnected, 0, errno};
    }
    if (ready == 0) return {ReadStatus::idle};
    // Even if POLLIN is set, bytes from the dying connection must not escape.
    if (descriptor.revents & (POLLHUP | POLLERR | POLLNVAL)) {
        return {ReadStatus::disconnected, 0, EIO};
    }
    if (!(descriptor.revents & POLLIN)) return {ReadStatus::idle};
    const ssize_t received = ::read(fd_, buffer, capacity);
    if (received > 0) return {ReadStatus::data, static_cast<std::size_t>(received)};
    if (received == 0 || errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
        return {ReadStatus::idle};
    }
    return {ReadStatus::disconnected, 0, errno};
}

}  // namespace lslidar_driver
