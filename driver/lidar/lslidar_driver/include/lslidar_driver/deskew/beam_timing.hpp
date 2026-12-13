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

// N10Plus field inference, not a manufacturer guarantee. Only the driver
// assigns CLEAR. Never reinterpret recorded UNKNOWN samples from their bytes.
inline constexpr double inferred_range_m = 5.0;

inline State published_state(const Beam& beam, const std::vector<std::int64_t>& lower,
                             const std::vector<std::int64_t>& upper) {
    if (lower.size() != upper.size()) throw std::invalid_argument("unpaired angle masks");
    const auto normalize = [](std::int64_t v) { return (v % 36000 + 36000) % 36000; };
    const int angle = static_cast<int>(std::lround(-beam.angle * 18000 / 3.14159265358979323846));
    bool masked = false;
    for (std::size_t i = 0; i < lower.size(); ++i) {
        const auto lo = normalize(lower[i]), hi = normalize(upper[i]);
        //Compatible: any equal vendor mask pair disables the entire mask list.
        if (lo == hi) return beam.state;
        if (lo < hi ? (angle >= lo && angle < hi) : (angle >= lo || angle < hi)) masked = true;
    }
    return masked ? State::unknown : beam.state;
}

// A single packet must progress forward without spanning a half turn
// (the same discontinuity used to detect a new sweep).
inline bool usable_arc(int start, int end) {
    const int span = (end - start + 36000) % 36000;
    return start >= 0 && start < 36000 && end >= 0 && end < 36000 && span > 0 && span < 18000;
}

inline int group_angle(int start, int end, int group) {
    const int span = (end - start + 36000) % 36000;
    return (start + static_cast<int>(span * (group / 15.f))) % 36000;
}

inline double bearing(int angle) {
    return -angle * 3.14159265358979323846 / 18000.;
}

//Compatible: both the live decoder and v3 replay require explicit CLEAR.
// A zero pair in an older UNKNOWN record may have been masked.
template<class Raw>
bool clear_pair(const Raw& a, const Raw& b, double end_time) {
    return static_cast<State>(a.state) == State::clear && static_cast<State>(b.state) == State::clear &&
        a.packet && a.packet == b.packet && a.group < 16 && a.group == b.group &&
        a.echo == 0 && b.echo == 1 && !a.raw_mm && !b.raw_mm && !a.intensity && !b.intensity &&
        a.start_angle == b.start_angle && a.end_angle == b.end_angle &&
        usable_arc(a.start_angle, a.end_angle) &&
        a.angle == b.angle && std::abs(a.angle - bearing(group_angle(a.start_angle, a.end_angle, a.group))) < 1e-9 &&
        a.time == b.time && a.received_at == b.received_at && a.time_uncertainty == b.time_uncertainty &&
        std::isfinite(end_time) && a.time > 0 && a.time <= a.received_at && a.received_at <= end_time &&
        std::isfinite(a.time_uncertainty) && a.time_uncertainty > 0 &&
        a.received_at - a.time <= a.time_uncertainty + 1e-6;
}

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
        // LslidarPacket.data has spare capacity. Only its first 108 bytes
        // constitute the frame accepted by N10PlusParser.
        if (bytes.size() < 108 || bytes[0] != 0xa5 || bytes[1] != 0x5a) return std::nullopt;
        std::uint8_t sum = 0;
        for (int i = 0; i < 107; ++i) sum += bytes[i];
        if (sum != bytes[107]) return std::nullopt;
        if (!std::isfinite(received)) { reset(); return std::nullopt; }
        if (previous_ && received < *previous_) reset();
        const int raw_start = (bytes[5] << 8) | bytes[6];
        const int raw_end = (bytes[105] << 8) | bytes[106];
        const int start = raw_start % 36000, end = raw_end % 36000;
        const bool allow_clear = usable_arc(raw_start, raw_end) &&
            min_ <= inferred_range_m && max_ >= inferred_range_m;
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
            const int angle = group_angle(start, end, group);
            const double time = received - duration * (15 - group) / 15.;
            if (last_angle_ && *last_angle_ - angle > 18000) {
                if (synchronized_) result = Sweep{source_, ++circle_, received, std::move(beams_)};
                beams_.clear();
                synchronized_ = true;
            }
            last_angle_ = angle;
            if (!synchronized_) continue;
            const auto first = bytes.begin() + 7 + group * 6;
            const bool no_return = allow_clear &&
                time > 0 && time <= received && std::isfinite(uncertainty) &&
                std::all_of(first, first + 6, [](auto byte) { return byte == 0; });
            for (int echo = 0; echo < 2; ++echo) {
                const int offset = 7 + group * 6 + echo * 3;
                const auto mm = static_cast<std::uint16_t>((bytes[offset] << 8) | bytes[offset + 1]);
                Beam beam{packet, group, echo, start, end, mm, bytes[offset + 2],
                          bearing(angle), received, time, uncertainty, State::unknown};
                if (mm > 0 && mm * .001 >= min_ && mm * .001 <= max_) beam.state = State::hit;
                else if (no_return) beam.state = State::clear;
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
