#ifdef NDEBUG
#undef NDEBUG
#endif
#include "lslidar_driver/timed_sweep_ros.hpp"
#include "lslidar_driver/deskew/deskew.hpp"

#include <cassert>
#include <cmath>
#include <iostream>

using namespace lslidar_driver;

namespace {
using Packet = lslidar_msgs::msg::LslidarPacket;
using Beam = lslidar_msgs::msg::TimedBeam;

void echo(Packet& packet, int group, int slot, int mm, int intensity) {
    const auto offset = 7 + group*6 + slot*3;
    packet.data[offset] = mm >> 8;
    packet.data[offset+1] = mm & 255;
    packet.data[offset+2] = intensity;
}

void acquisition_frame() {
    ScanConfig config;
    config.body_filter = BodyFilter::from_parameters({.6, .5, .1, 0, 1, 0, 0, 1});
    deskew::Sweep source{"fixture", 1, 2, {}};
    for (const auto mm : {200, 400}) {
        deskew::Beam beam;
        beam.state = deskew::State::hit;
        beam.raw_mm = mm;
        beam.echo = source.beams.size();
        beam.time = beam.received_at = 1;
        source.beams.push_back(beam);
    }
    const auto timed = timed_message(source, config);
    assert(source.beams.front().state == deskew::State::hit);
    for (std::size_t i = 0; i < source.beams.size(); ++i)
        source.beams[i].state = static_cast<deskew::State>(timed.beams[i].state);
    // A 70 cm translation puts the near return behind the circle-end body
    // and the far one inside it. Their acquisition-time decisions must stand.
    const deskew::Prediction motion{1, {{1, {}}, {2, {.7, 0, .2}}}};
    const auto result = deskew::compensate(source, motion, {.1, 0, 0});
    assert(!result->beams.front().geometry_valid);
    const auto& outside = result->beams.back();
    assert(outside.geometry_valid && outside.state == deskew::State::hit);
    assert(std::abs(std::hypot(outside.endpoint.x, outside.endpoint.y) - .2) < 1e-8);
    config.disable_min = {0};
    config.disable_max = {1};
    assert(timed_message(source, config).beams[1].state == Beam::UNKNOWN);
}

void circle(bool covered, bool enabled) {
    ScanConfig config;
    if (covered) {
        config.min_range = .2;
        config.high_precision = true;  // Distinct bin for each of the 80 firings.
    }
    if (enabled) config.body_filter = BodyFilter::from_parameters({.6, .5, 0, 0, 1, 0, 0, 1});
    ScanBuilder builder(config);
    deskew::BeamTiming timing("fixture", config.frequency, config.min_range, config.max_range);
    std::optional<sensor_msgs::msg::LaserScan> scan;
    std::optional<deskew::Sweep> sweep;
    double now = 10;
    for (int start : {35500, 0, 9000, 18000, 27000, 35500, 0}) {
        Packet packet{};
        auto& data = packet.data;
        data[0] = 0xa5;
        data[1] = 0x5a;
        data[5] = start >> 8;
        data[6] = start & 255;
        data[105] = (start+450) >> 8;
        data[106] = (start+450) & 255;
        for (int group = 0; group < 16; ++group) {
            echo(packet, group, 0, 200, 17);
            echo(packet, group, 1, covered ? 200 : 210, 18);
        }
        if (!covered && start == 0) {
            echo(packet, 0, 1, 400, 42);  // Self then external.
            echo(packet, 1, 0, 600, 43);  // Same bin, reverse order.
            echo(packet, 8, 0, 500, 44);
            echo(packet, 10, 1, 0, 0);   // Self plus zero must stay unknown.
            echo(packet, 12, 0, 0, 0);
            echo(packet, 12, 1, 0, 0);   // Real dual zero.
        }
        for (int i = 0; i < 107; ++i) data[107] += data[i];
        now += .02;
        if (auto ready = builder.accept(packet, now)) scan = std::move(ready);
        if (auto ready = timing.accept(data, now)) sweep = std::move(ready);
    }
    // Only three external returns at most. Filtering must not drop a complete scan.
    assert(scan && sweep);
    const auto timed = timed_message(*sweep, config);
    assert(timed.beams.size() == 160 && timed.projection_bins == scan->ranges.size());
    assert(timed.beams[0].raw_mm == 200 && timed.beams[0].intensity == 17);
    assert(timed.beams[0].state == (enabled ? Beam::UNKNOWN : Beam::HIT));
    if (!enabled) {
        assert(std::abs(scan->ranges[270] - .2) < 1e-5);
        return;
    }
    unsigned finite = 0, unknown = 0;
    for (std::size_t i = 0; i < scan->ranges.size(); ++i) {
        const auto distance = scan->ranges[i];
        if (std::isnan(distance)) ++unknown;
        if (!std::isfinite(distance)) {
            assert(std::isnan(scan->intensities[i]));
            continue;
        }
        ++finite;
        assert((std::abs(distance - .4) < 1e-5 && scan->intensities[i] == 42) ||
               (std::abs(distance - .5) < 1e-5 && scan->intensities[i] == 44));
    }
    assert(unknown > 0 && finite == (covered ? 0u : 2u));
    // A self return exactly at min_range cannot become an empty (+inf) bin
    // when the vendor float Cartesian conversion rounds down slightly.
    if (covered) assert(unknown == 80);
    for (std::size_t i = 0; i < timed.beams.size(); ++i) {
        const auto& raw = sweep->beams[i];
        const auto& out = timed.beams[i];
        assert(out.raw_mm == raw.raw_mm && out.intensity == raw.intensity && out.time == raw.time);
        assert(out.packet == raw.packet && out.group == raw.group && out.echo == raw.echo);
        assert(out.angle == raw.angle && out.received_at == raw.received_at &&
               out.time_uncertainty == raw.time_uncertainty);
        if (!covered && (i == 1 || i == 2 || i == 16)) assert(out.state == Beam::HIT);
        else if (!covered && (i == 24 || i == 25)) assert(out.state == Beam::CLEAR);
        else assert(out.state == Beam::UNKNOWN);
    }
}
}

int main() {
    assert(!BodyFilter::from_parameters({}));
    assert(!BodyFilter::from_parameters({.6, 0, 0, 0, 1, 0, 0, 1}));
    assert(!BodyFilter::from_parameters({.6, .5, NAN, 0, 1, 0, 0, 1}));
    assert(!BodyFilter::from_parameters({.6, .5, 0, 0, 0, 0, 0, 0}));
    const auto centered = BodyFilter::from_parameters({.6, .5, 0, 0, 1, 0, 0, 1});
    assert(centered);
    for (int angle : {0, 18000, 9000, 27000}) {
        int edge = angle % 18000 == 0 ? 300 : 250;
        assert(centered->contains(deskew::bearing(angle), edge));
        assert(!centered->contains(deskew::bearing(angle), edge+1));
    }
    const auto corner = BodyFilter::from_parameters({.6, .5, .1, .25, 1, 0, 0, -1});
    assert(corner && corner->contains(0, 200) && !corner->contains(0, 201));
    const auto side = BodyFilter::from_parameters({.55, .55, .15699, .00201, 0, -1, 1, 0});
    assert(side && side->contains(0, 272) && !side->contains(0, 273));
    const auto tilt = BodyFilter::from_parameters({.6, .5, 0, 0, .5, 0, 0, -1});
    assert(tilt && tilt->contains(0, 600) && !tilt->contains(0, 601));
    acquisition_frame();
    circle(false, true);
    circle(true, true);
    circle(false, false);
    std::cout << "raw scan and timed sweep body filtering passed\n";
}
