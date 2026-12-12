#pragma once

#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>
#include <utility>

namespace lslidar_driver::deskew {
enum class State : std::uint8_t { unknown, hit, clear };
struct Beam {
    std::uint64_t packet = 0;
    int group = 0, echo = 0, start_angle = 0, end_angle = 0;
    std::uint16_t raw_mm = 0;
    std::uint8_t intensity = 0;
    // Estimated acquisition interval is [time-time_uncertainty, received_at].
    // The nominal time interpolates host packet receipt chronology. Host/device
    // buffering latency is not bounded by the protocol: this is an estimate only.
    double angle = 0, received_at = 0, time = 0, time_uncertainty = 0;
    State state = State::unknown;
};
struct Sweep {
    std::string source;
    std::uint64_t circle = 0;
    double end_time = 0;
    std::vector<Beam> beams;
};

// Reception-based estimate, not a device clock or a certified error bound.
// Both echoes in a group share acquisition time. No angle-bucket sorting.
class BeamTiming {
public:
    BeamTiming(std::string source, double frequency, double min_range, double max_range)
        : source_(std::move(source)), period_(1 / frequency), min_(min_range), max_(max_range) {
        if (!std::isfinite(frequency) || frequency < 6 || frequency > 12 ||
            !std::isfinite(min_) || !std::isfinite(max_) || min_ < 0 || max_ < min_)
            throw std::invalid_argument("invalid beam timing configuration");
    }
    // Keep counters across reconnects so identities cannot alias previous results.
    void reset() { previous_.reset(); last_angle_.reset(); synchronized_ = false; beams_.clear(); }
    template<class Bytes>
    std::optional<Sweep> accept(const Bytes& bytes, double received) {
        if (!std::isfinite(received)) { reset(); return std::nullopt; }
        if (previous_ && received < *previous_) reset();
        const int start = ((bytes[5] << 8) | bytes[6]) % 36000;
        const int end = ((bytes[105] << 8) | bytes[106]) % 36000;
        const int span = (end - start + 36000) % 36000;
        const double angular_duration = period_ * span / 36000.;
        const double elapsed = previous_ ? received - *previous_ : period_;
        // UART may deliver several packets in one read. Preserve packet chronology
        // even when their host receipt timestamps are equal; uncertainty records
        // the disagreement with the angular/frequency duration estimate.
        const double duration = previous_ ? elapsed : angular_duration;
        // 108 UART bytes, 8N1 at 460800 baud; host gaps also include batching.
        // Estimated older-side latency allowance, never a certified device bound.
        const double uncertainty = std::max({angular_duration, elapsed, 108. * 10 / 460800});
        const auto packet = ++packet_;
        std::optional<Sweep> result;
        for (int group = 0; group < 16; ++group) {
            const int angle = (start + static_cast<int>(span * (group / 15.f))) % 36000;
            const double time = received - duration * (15 - group) / 15.;
            if (last_angle_ && *last_angle_ - angle > 18000) {
                if (synchronized_) result = Sweep{source_, ++circle_, received, std::move(beams_)};
                beams_.clear();
                synchronized_ = true;
            }
            last_angle_ = angle;
            if (!synchronized_) continue;
            for (int echo = 0; echo < 2; ++echo) {
                const int offset = 7 + group * 6 + echo * 3;
                const auto mm = static_cast<std::uint16_t>((bytes[offset] << 8) | bytes[offset + 1]);
                Beam beam{packet, group, echo, start, end, mm, bytes[offset + 2],
                          -angle * 3.14159265358979323846 / 18000., received,
                          time, uncertainty, State::unknown};
                // Zero/sentinel and filtered returns have no established clear semantics.
                if (mm > 0 && mm * .001 >= min_ && mm * .001 <= max_) beam.state = State::hit;
                beams_.push_back(beam);
            }
        }
        previous_ = received;
        // Bound malformed streams that never cross zero; discard, never emit free space.
        if (beams_.size() > 32768) reset();
        return result;
    }
private:
    std::string source_;
    double period_, min_, max_;
    std::uint64_t packet_ = 0, circle_ = 0;
    std::optional<double> previous_;
    std::optional<int> last_angle_;
    bool synchronized_ = false;
    std::vector<Beam> beams_;
};
}  // namespace lslidar_driver::deskew
