#include "lslidar_driver/deskew/deskew.hpp"
#include <cassert>
#include <fstream>
#include <iostream>
using namespace lslidar_driver::deskew;
bool close(double a, double b) { return std::abs(a-b) < 1e-8; }
void seal(std::array<unsigned char, 108>& packet) {
    packet[0] = 0xa5;
    packet[1] = 0x5a;
    packet.back() = 0;
    for (int i = 0; i < 107; ++i) packet.back() += packet[i];
}

void no_return_cases() {
    BeamTiming timing("mixed", 10, .15, 5);
    BeamTiming short_range("short", 10, .15, 4.99);
    std::array<unsigned char, 108> bytes{};
    std::optional<Sweep> sweep, limited;
    for (int start : {35000, 0, 1000, 2000, 35000, 0}) {
        const int end = start + 950;
        bytes[5] = start >> 8; bytes[6] = start & 255;
        bytes[105] = end >> 8; bytes[106] = end & 255;
        bytes[7+6+2] = 42;       // zero distance with intensity
        bytes[7+12+4] = 106;     // second echo too close
        bytes[7+18] = 20;        // first echo beyond configured range
        bytes[7+24+3] = 4;       // second echo hit
        seal(bytes);
        if (start == 1000) bytes.back() ^= 1;
        if (start == 2000) {
            std::array<unsigned char, 107> partial{};
            std::copy_n(bytes.begin(), partial.size(), partial.begin());
            assert(!timing.accept(partial, 2));
            bytes[0] = 0;
        }
        if (auto result = timing.accept(bytes, 2)) sweep = std::move(result);
        if (auto result = short_range.accept(bytes, 2)) limited = std::move(result);
    }
    assert(sweep && limited && sweep->beams.size() == 64);
    for (const auto& b : limited->beams) assert(b.state != State::clear);
    for (const auto& b : sweep->beams) {
        assert(b.start_angle == 0 || b.start_angle == 35000);
        if (b.group == 4 && b.echo == 1) assert(b.state == State::hit);
        else if (b.group >= 1 && b.group <= 4) assert(b.state == State::unknown);
        else assert(b.state == State::clear);
    }
    sweep->beams.resize(2);
    Prediction covered{1, {{1, {}, 0, .01}, {2, {}, 0, .01}}};
    const auto clear = compensate(*sweep, covered, {.5,0,0});
    for (const auto& b : clear->beams) {
        assert(b.geometry_valid && b.state == State::clear && !b.raw.raw_mm);
        assert(close(b.endpoint.x, 5.5) && close(b.position_uncertainty, 5.5*.02));
    }
    Prediction missing{2, {{2, {}}}};
    assert(!compensate(*sweep, missing, {})->beams.front().geometry_valid);
    auto single = *sweep;
    single.beams.pop_back();
    assert(!compensate(single, covered, {})->beams.front().geometry_valid);
    for (auto& b : sweep->beams) {
        assert(published_state(b, {-100}, {0}) == State::clear);
        assert(published_state(b, {-100,0}, {100,0}) == State::clear);
        b.state = published_state(b, {-100}, {100});
        assert(b.state == State::unknown);
    }
    assert(!compensate(*sweep, covered, {})->beams.front().geometry_valid);
}

int main(int argc, char** argv) {
    no_return_cases();
    {
        // Coordinator reproduction: the prediction ends exactly at sweep.end_time.
        BeamTiming real_interface("8Hz", 8, .15, 50);
        std::optional<Sweep> sweep8;
        for (int j = 0; j <= 72; ++j) {
            std::array<unsigned char, 108> packet{};
            const int start = j % 36 * 1000, end = start + 950;
            packet[5] = start >> 8; packet[6] = start & 255;
            packet[105] = end >> 8; packet[106] = end & 255;
            for (int k = 0; k < 32; ++k) packet[7+k*3] = 4; // 1024mm
            seal(packet);
            if (auto s = real_interface.accept(packet, 1+j/288.)) sweep8 = std::move(s);
        }
        assert(sweep8 && sweep8->beams.size() == 1152);
        Prediction stationary{10, {{0, {}}, {sweep8->end_time, {}}}};
        auto result = compensate(*sweep8, stationary, {.5, .2, .1});
        std::size_t valid = 0;
        for (const auto& beam : result->beams) {
            valid += beam.geometry_valid;
            assert(close(beam.position_uncertainty, 0));
            assert(close(beam.origin.x, .5) && close(beam.origin.y, .2));
        }
        assert(valid == 1152);
        Prediction moving{11, {{0, {0, 0, 0}, .01, .002},
            {sweep8->end_time, {2*sweep8->end_time, 0, .7*sweep8->end_time}, .01, .002}}};
        auto motion = compensate(*sweep8, moving, {.5, .2, .1});
        double max_error = 0;
        const auto r = moving.points.back().pose;
        const Pose inverse{-std::cos(r.yaw)*r.x, std::sin(r.yaw)*r.x, -r.yaw};
        for (const auto& beam : motion->beams) {
            assert(beam.geometry_valid && beam.position_uncertainty >= .02);
            // Check both ends of the causal timing interval against the full
            // lever-arm moving geometry, not just the estimated acquisition time.
            for (double t : {beam.raw.time-beam.raw.time_uncertainty, beam.raw.received_at}) {
                const auto sensor = compose(compose(inverse, {2*t, 0, .7*t}), {.5, .2, .1});
                const auto truth = compose(sensor, {1.024*std::cos(beam.raw.angle),
                                                   1.024*std::sin(beam.raw.angle), 0});
                const double error = std::hypot(truth.x-beam.endpoint.x, truth.y-beam.endpoint.y);
                max_error = std::max(max_error, error);
                assert(error <= beam.position_uncertainty);
            }
        }
        std::cout << "8Hz valid=" << valid << "/1152; moving endpoint max error=" << max_error << '\n';
    }
    BeamTiming timing("fixture", 10, .15, 50);
    {
        BeamTiming batched("batched", 10, .15, 50);
        std::array<unsigned char, 108> bytes{};
        std::optional<Sweep> completed;
        for (int start : {35000, 500, 18000, 35000, 500}) {
            bytes[5] = start >> 8; bytes[6] = start & 255;
            const int end = (start + 1500) % 36000;
            bytes[105] = end >> 8; bytes[106] = end & 255;
            seal(bytes);
            if (auto result = batched.accept(bytes, 2)) completed = std::move(result);
        }
        assert(completed);
        double previous = -INFINITY;
        for (const auto& b : completed->beams) {
            assert(b.time >= previous && b.state == State::clear && !b.raw_mm && !b.intensity);
            previous = b.time;
        }
    }
    if (argc > 1) {
        std::ifstream input(argv[1], std::ios::binary);
        std::array<unsigned char, 108> packet{};
        std::optional<Sweep> sweep;
        double t = 1;
        while (input.read(reinterpret_cast<char*>(packet.data()), packet.size())) {
            auto result = timing.accept(packet, t);
            if (result) sweep = std::move(result);
            t += .005;
        }
        assert(sweep && !sweep->beams.empty());
        bool near = false;
        double previous = -INFINITY;
        for (std::size_t i = 0; i < sweep->beams.size(); i += 2) {
            const auto& a = sweep->beams[i]; const auto& b = sweep->beams[i+1];
            assert(a.echo == 0 && b.echo == 1 && a.group == b.group);
            assert(a.time == b.time && a.time >= previous);
            assert(a.raw_mm == 4000 && b.raw_mm == 100);
            assert(a.state == State::hit && b.state == State::unknown);
            near = true; previous = a.time;
        }
        assert(near);
        // Missing packets create no synthetic beams or clear observations.
        assert(sweep->beams.size() < 32 * 24);
        const auto old_circle = sweep->circle;
        timing.reset();
        assert(!timing.accept(packet, t));
        assert(old_circle > 0);
    }
    Beam beam; beam.raw_mm = 2000; beam.time = 0; beam.state = State::hit;
    Sweep sweep{"fixture", 4, 1, {beam}};
    Prediction still{7, {{-1, {}}, {2, {}}}};
    auto stationary = compensate(sweep, still, {.5, 0, 0});
    assert(stationary->prediction_version == 7 && stationary->circle == 4);
    assert(stationary->beams[0].geometry_valid);
    assert(close(stationary->beams[0].origin.x, .5));
    assert(close(stationary->beams[0].endpoint.x, 2.5));
    // Circular body trajectory, radius 1, with a 0.5m sensor lever arm.
    const double pi = 3.14159265358979323846;
    Prediction arc{8, {{0, {0, 0, 0}}, {1, {1, 1, pi/2}}}};
    auto curved = compensate(sweep, arc, {.5, 0, 0});
    assert(close(curved->beams[0].origin.x, -1));
    assert(close(curved->beams[0].origin.y, .5));
    assert(close(curved->beams[0].endpoint.x, -1));
    assert(close(curved->beams[0].endpoint.y, -1.5));
    Prediction missing{9, {{.5, {}}, {1, {}}}};
    auto unknown = compensate(sweep, missing, {});
    assert(!unknown->beams[0].geometry_valid && unknown->beams[0].state == State::unknown);
    sweep.beams[0].time_uncertainty = .1;
    assert(!compensate(sweep, arc, {})->beams[0].geometry_valid);
    // An interior excursion must contribute even when interval endpoints agree.
    sweep.beams[0].time = .5; sweep.beams[0].time_uncertainty = .5;
    sweep.beams[0].received_at = 1;
    Prediction excursion{12, {{0, {}}, {.25, {1, 0, 0}}, {.5, {}}, {1, {}}}};
    const auto propagated = compensate(sweep, excursion, {});
    assert(propagated->beams[0].geometry_valid);
    assert(propagated->beams[0].position_uncertainty >= 2);
    // Relative noise is already referenced to the circle end. Include the
    // farther receipt, motion during acquisition and the yaw arm exactly once.
    Prediction relative{13, {{0, {}, .5, .2}, {.5, {}, .01, .002}, {1, {}},
                             {1.1, {.1, 0, .01}, .02, .003}}, 1.};
    sweep.beams[0].time_uncertainty = 0;
    sweep.beams[0].received_at = 1.1;
    const auto hit = compensate(sweep, relative, {.5, 0, 0})->beams[0];
    assert(hit.geometry_valid && close(hit.yaw_uncertainty, .003+.01));
    assert(close(hit.position_uncertainty, .02+.1+2.5*(.003+.01)));
    sweep.beams[0].time_uncertainty = .6;
    assert(!compensate(sweep, relative, {})->beams[0].geometry_valid);
    // Frozen input and old shared result are not mutated by a new version.
    assert(stationary->prediction_version == 7 && close(stationary->beams[0].endpoint.x, 2.5));
    std::cout << "beam timing and deskew scenarios passed\n";
}
