// Offline adapter benchmark. Same L/S/R input and original matcher as scan_matcher_replay.
#include "vehicle_telemetry.hpp"
#include <algorithm>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
using namespace minimal_vehicle::telemetry;
namespace sm = senior_motion_estimation::scan_matching;
namespace {
std::int64_t stamp_ns(const std::string& token) {
    const auto dot = token.find('.');
    const auto seconds = token.substr(0,dot);
    auto fraction = dot == std::string::npos ? std::string() : token.substr(dot+1);
    const auto digits = [](const auto& s) {
        return std::all_of(s.begin(),s.end(),[](char c) { return c >= '0' && c <= '9'; });
    };
    if (seconds.empty() || seconds.size()>10 || !digits(seconds) || fraction.size()>9 || !digits(fraction))
        throw std::runtime_error("invalid decimal ROS stamp");
    fraction.append(9-fraction.size(),'0');
    const auto whole = std::stoll(seconds), nanos = std::stoll(fraction);
    if (whole > (std::numeric_limits<std::int64_t>::max()-nanos)/1000000000LL)
        throw std::runtime_error("stamp exceeds int64");
    return whole*1000000000LL+nanos;
}
struct ImuRow { std::int64_t stamp; std::string frame; std::array<double,4> q, installation; };
std::optional<ImuRow> read_imu(std::ifstream& input) {
    ImuRow row;
    if (!(input >> row.stamp)) {
        if (!input.eof()) throw std::runtime_error("invalid IMU stamp");
        return std::nullopt;
    }
    if (!(input >> row.frame)) throw std::runtime_error("missing IMU frame");
    for (auto& n : row.q) if (!(input >> n)) throw std::runtime_error("missing IMU quaternion");
    for (auto& n : row.installation) if (!(input >> n)) throw std::runtime_error("missing installation quaternion");
    return row;
}
}
int main(int argc, char** argv) {
    try {
        if (argc != 4 && argc != 5)
            throw std::runtime_error("usage: vehicle_telemetry_replay body_from_laser_x y yaw [imu.txt]");
        const Pose installation{std::stod(argv[1]),std::stod(argv[2]),std::stod(argv[3])};
        std::ifstream imu;
        std::optional<ImuRow> next_imu;
        if (argc == 5) {
            imu.open(argv[4]);
            if (!imu) throw std::runtime_error("cannot open IMU sidecar");
            next_imu = read_imu(imu);
        }
        std::ostream output(std::cout.rdbuf());
        std::cout.rdbuf(std::cerr.rdbuf());
        output << std::setprecision(17);
        std::string command;
        sm::MatcherLimits limits;
        if (!(std::cin >> command) || command != "L") throw std::runtime_error("limits header required");
        if (!(std::cin >> limits.max_interval_ms >> limits.range_limit >> limits.min_response >>
              limits.max_residual >> limits.min_inlier_fraction >> limits.min_spread >>
              limits.min_translation_observability >> limits.min_yaw_observability >>
              limits.max_variance >> limits.reanchor_distance >> limits.reanchor_yaw >> limits.min_rays))
            throw std::runtime_error("invalid limits header");
        sm::LocalMatcher matcher(limits);
        Sample sample;
        sample.source_id = "offline-replay";
        std::optional<std::int64_t> origin, previous;
        while (std::cin >> command) {
            const auto total_start = std::chrono::steady_clock::now();
            if (command == "R") {
                matcher.reset(); origin.reset(); previous.reset(); sample.attitude.reset();
                continue;
            }
            if (command != "S") throw std::runtime_error("unknown record");
            sm::LaserScan scan;
            std::string token;
            std::size_t count;
            if (!(std::cin >> token >> scan.angle_min >> scan.angle_increment >> scan.range_min >> scan.range_max >> count)
                || count > 10000) throw std::runtime_error("invalid scan header");
            const auto current = stamp_ns(token);
            if (!origin) origin = current;
            scan.stamp = static_cast<double>(current-*origin)/1e9;
            for (std::size_t i=0; i<count; ++i) {
                if (!(std::cin >> token)) throw std::runtime_error("incomplete scan");
                std::size_t used;
                const auto value = std::stod(token,&used);
                if (used != token.size()) throw std::runtime_error("invalid beam");
                scan.ranges.push_back(value);
            }
            while (next_imu && next_imu->stamp <= current) {
                sample.attitude = body_attitude(next_imu->stamp,next_imu->frame,next_imu->q,next_imu->installation);
                next_imu = read_imu(imu);
            }
            const auto core_start = std::chrono::steady_clock::now();
            const auto result = matcher.update(scan);
            const double core_seconds = std::chrono::duration<double>(std::chrono::steady_clock::now()-core_start).count();
            sample.sequence++;
            sample.end_ns = current;
            sample.start_ns = result.valid ? previous : std::nullopt;
            sample.valid = result.valid; sample.reason = result.reason; sample.rates.reset();
            if (result.valid && previous)
                sample.rates = body_rates(result.sensor_delta,installation,(current-*previous)/1e9);
            const auto encoded = encode(sample);
            const double total_seconds = std::chrono::duration<double>(std::chrono::steady_clock::now()-total_start).count();
            output << "{\"stamp_ns\":" << current << ",\"start_ns\":";
            if (sample.start_ns) output << *sample.start_ns; else output << "null";
            output << ",\"valid\":" << (result.valid ? "true" : "false")
                   << ",\"reason\":" << std::quoted(result.reason)
                   << ",\"seconds\":" << core_seconds << ",\"total_seconds\":" << total_seconds
                   << ",\"completed_match\":" << (result.diagnostics.match ? "true" : "false")
                   << ",\"sensor_delta\":[" << result.sensor_delta.x << ',' << result.sensor_delta.y << ','
                   << result.sensor_delta.yaw << "],\"telemetry\":" << encoded << "}\n";
            if (result.valid || result.reason == "initializing") previous = current;
            else { origin.reset(); previous.reset(); }
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n'; return 2;
    }
}
