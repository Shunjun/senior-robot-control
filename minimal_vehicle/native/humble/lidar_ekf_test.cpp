#include "sweep_fusion.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace minimal_vehicle::telemetry;
constexpr double degree = 3.141592653589793 / 180;
void check(bool ok) {
    if (!ok) throw std::runtime_error("lidar EKF regression");
}
void test_observation() {
    const Pose mount{1, 0, 0};
    const double theta = .02;
    const auto obs = observation(0, 100000000, {std::cos(theta)-1, std::sin(theta), theta},
                                 mount, mount, {0, 0, 0, 0, 0, 0, 0, 0, 1e-6});
    check(std::abs(obs.rates.vy) < 1e-9 && std::abs(obs.rates.wz-.2) < 1e-9);
    check(std::abs(obs.cov[5]+1e-4) < 1e-8 && std::abs(obs.cov[8]-1e-4) < 1e-8);
}

void test_deadband() {
    Stillness gate;
    for (auto [input, expected] : {std::pair{.4, false}, {.3, true}, {.4, true}, {.5, false},
                                  {-.4, false}, {-.3, true}, {-.4, true}, {-.5, false}})
        check(gate.suppress(input*degree, true) == expected);
}

void test_delayed_measurement() {
    LidarEkf filter;
    check(!filter.scan({1, 100000001, {0, 0, 0}, {}}));
    for (int i = 1; i <= 25; ++i) {
        int64_t t = i*10000000;
        filter.wheel(t, 1, 0);
        check(filter.gyro(t, 0));
    }
    const double prior = filter.covariance[0];
    check(filter.scan({110000000, 210000000, {.5, 0, 0}, {}}));
    check(std::abs(filter.pose.x-.19) < 1e-10);
    check(filter.covariance[0] >= 0 && filter.covariance[0] < prior);
    const double posterior = filter.pose.x;
    check(!filter.scan({210000000, 250000000, {10, 0, 0}, {}}));
    check(filter.pose.x == posterior);
    check(filter.bias() == 0);
}

void test_stationary_and_reverse() {
    LidarEkf filter;
    double baseline = 0;
    int64_t t = 1;
    filter.wheel(t, 0, 0);
    check(filter.gyro(t, .15*degree));
    auto tick = [&](double raw) {
        t += 10000000;
        filter.wheel(t, 0, 0);
        check(filter.gyro(t, raw));
    };
    for (int i = 1; i <= 12000; ++i) {
        double raw = (.15+.05*i/12000)*degree;
        baseline += raw*.01;
        tick(raw);
        if (i == 1) check(filter.rates.wz == raw);
        if (i%10 == 0) {
            ScanMotion scan{t-100000000, t, {0, 0, 0}, {}};
            check(filter.scan(scan) == (i%20 == 10));
            check(!filter.scan(scan));
        }
        if (i == 1000 || i == 6000 || i == 12000)
            std::cerr<<i/100<<"s raw yaw "<<baseline/degree<<" filtered "<<filter.pose.yaw/degree
                     <<" bias "<<filter.bias()/degree<<'\n';
    }
    check(std::abs(filter.pose.yaw) < degree && filter.bias() > .18*degree);
    const double learned = filter.bias();
    auto degraded = filter;
    degraded.missing();
    for (int i = 1; i <= 1000; ++i) {
        const int64_t now = t+i*10000000LL;
        degraded.wheel(now, 0, 0);
        check(degraded.gyro(now, .25*degree));
        check(degraded.bias() == learned && degraded.rates.wz > 0);
    }
    for (double direction : {1., -1.}) {
        for (int i = 0; i < 10; ++i) tick(learned+direction*.15*degree);
        filter.scan({t-100000000, t, {0, 0, direction*.15*degree}, {}});
        tick(learned+direction*.15*degree);
        check(direction*filter.rates.wz > 0 && learned == filter.bias());
    }
}

void test_single_sweep() {
    struct Matcher {
        int calls = 0;
        void reset() {}
        sm::MatchResult update(const sm::LaserScan& scan) {
            check(scan.ranges.size() == 540);
            sm::MatchResult r;
            if (++calls == 1) r.reason = "initializing";
            else {
                r.valid = true;
                r.sensor_delta = {.05, 0, .02};
                r.covariance[8] = 1e-6;
            }
            return r;
        }
    } matcher;
    LidarEkf filter;
    SweepFusion fusion;
    int compensations = 0;
    auto compensate = [&](const auto& sweep, const auto& prediction, const auto& mount) {
        ++compensations;
        check(compensations == matcher.calls+1);
        return deskew::compensate(sweep, prediction, mount);
    };
    auto tick = [&](int i) {
        const int64_t t = i*10000000LL;
        filter.wheel(t, 1, 0);
        check(filter.gyro(t, 0));
    };
    const deskew::Pose mount{1, 0, 0};
    deskew::Sweep first{"driver", 1, .1, {}};
    for (int i = 1; i <= 10; ++i) tick(i);
    check(fusion.process(filter, matcher, first, *window(first, 540), mount, compensate).has_value());

    deskew::Beam beam;
    beam.time = .15;
    beam.time_uncertainty = .01;
    beam.received_at = .21;
    beam.state = deskew::State::hit;
    beam.raw_mm = 2000;
    deskew::Sweep second{"driver", 2, .2, {beam}};
    const auto w = *window(second, 540);
    for (int i = 11; i <= 20; ++i) tick(i);
    check(!fusion.process(filter, matcher, second, w, mount, compensate));
    check(matcher.calls == 1 && compensations == 1);
    tick(21);
    const auto prior = filter.freeze_prediction(w.oldest, w.latest);
    check(prior && prior->points.back().position_uncertainty > 0 &&
          prior->points.back().yaw_uncertainty > 0);
    const auto frame = fusion.process(filter, matcher, second, w, mount, compensate);
    check(frame && frame->motion && frame->result->prediction_version == prior->version);
    check(std::abs(frame->motion->rates.vy+.005) < 1e-9);
    check(std::abs(frame->motion->cov[8]-1e-4) < 1e-9);
    const auto after = filter.freeze_prediction(w.oldest, w.latest);
    check(after && after->version > prior->version);
    check(after->points.back().pose.x < prior->points.back().pose.x-.04);
    check(after->points.back().pose.x == filter.pose.x);
    const auto consumer = frame->result;
    tick(22);
    check(consumer == frame->result && consumer->circle == 2 && consumer->source == "driver");
    check(std::abs(consumer->beams[0].endpoint.x-2.95) < 1e-9);
    check(frame->projection.ranges[270] == static_cast<float>(2.95));
    check(compensations == 2 && matcher.calls == 2);

    struct Initializer {
        int resets = 0;
        void reset() { ++resets; }
        sm::MatchResult update(const sm::LaserScan& scan) {
            check(scan.ranges.size() == 675 && scan.stamp == 0);
            sm::MatchResult r;
            r.reason = "initializing";
            return r;
        }
    } initializer;
    for (int i = 0; i < 3; ++i) {
        tick(23+i);
        deskew::Sweep next{i ? "restart" : "driver", i ? uint64_t(i) : 3, (23+i)/100., {}};
        deskew::Pose installation{i == 2 ? .5 : 1., 0, 0};
        const auto new_frame = fusion.process(filter, initializer, next, *window(next, 675), installation);
        check(new_frame && !new_frame->motion && initializer.resets == i+1);
    }
}

void test_recorded_history() {
    LidarEkf filter;
    constexpr int64_t epoch = 1700000000000000000LL;
    for (int i = 0; i <= 10; ++i) {
        const auto stamp = epoch+i*10000000;
        filter.wheel(stamp, i <= 5 ? 1 : 0, 0);
        check(filter.gyro(stamp, 0));
    }
    const auto before = filter.freeze_prediction(1700000000., 1700000000.1);
    check(before && before->points.size() == 11);
    check(std::abs(before->points[2].pose.x-.02) < 1e-10);
    check(std::abs(before->points[8].pose.x-.05) < 1e-10);
    check(filter.scan({epoch, epoch+100000000, {.1, 0, 0}, {}}));
    const auto next = filter.freeze_prediction(1700000000., 1700000000.1);
    check(next && next->version > before->version);
    check(std::abs(before->points.back().pose.x-.05) < 1e-10);
    check(std::abs(next->points.back().pose.x-.01) < 1e-10);
    check(filter.gyro(epoch+2000000000, 0));
    const auto gap = filter.freeze_prediction(1700000000., 1700000002.);
    check(gap && gap->points.size() == 1 && !deskew::sample(*gap, 1700000001.));
}

void test_projection_and_identity() {
    deskew::Beam far;
    far.time = .08;
    far.received_at = .09;
    far.raw_mm = 3000;
    far.state = deskew::State::hit;
    auto near = far;
    near.echo = 1;
    near.raw_mm = 1000;
    auto clear = near;
    clear.angle = 1;
    clear.state = deskew::State::clear;
    auto unknown = near;
    unknown.state = deskew::State::unknown;
    unknown.raw_mm = 100;
    auto uncovered = near;
    uncovered.time_uncertainty = .1;
    uncovered.raw_mm = 50;
    deskew::Sweep sweep{"a", 99, .1, {far, near, clear, unknown, uncovered}};
    const deskew::Prediction p{1, {{.01, {}}, {.1, {}}}};
    const auto result = deskew::compensate(sweep, p, {.1, 0, 0});
    check(result->beams.size() == 5 && result->beams[1].raw.echo == 1);
    check(result->beams[2].state == deskew::State::clear);
    check(!result->beams[4].geometry_valid && result->beams[4].raw.state == deskew::State::hit);
    for (auto [hz, count] : {std::pair{8, 675u}, {10, 540u}}) {
        const auto bins = lslidar_driver::scan_geometry(hz, false).bins;
        check(bins == count && window(sweep, bins).has_value());
        const auto scan = project_hits(*result, bins);
        check(scan.ranges.size() == count);
        check(std::abs(scan.angle_increment*count-2*3.141592653589793) < 1e-6);
        size_t hits = 0;
        for (size_t i = 0; i < scan.ranges.size(); ++i) {
            if (std::isnan(scan.ranges[i])) continue;
            check(scan.ranges[i] == 1.1f);
            check(std::abs(scan.angle_min+i*scan.angle_increment) < .51*scan.angle_increment);
            ++hits;
        }
        check(hits == 1);
    }
    // Two distinct 8 Hz returns straddle zero but fall in one 10 Hz bucket.
    auto left = near, right = far;
    left.angle = -.004;
    right.angle = .004;
    const auto pair = deskew::compensate({"pair", 1, .1, {left, right}}, p, {.1, 0, 0});
    const auto eight = project_hits(*pair, 675);
    const auto ten = project_hits(*pair, 540);
    check(std::isfinite(eight.ranges[337]) && std::isfinite(eight.ranges[338]));
    check(ten.ranges[270] == eight.ranges[337] && pair->beams.size() == 2);
    check(lslidar_driver::scan_geometry(8, true).bins == 6750);
    check(lslidar_driver::scan_geometry(10, true).bins == 5400);
    check(lslidar_driver::scan_geometry(7, true).bins == 7721);
    check(lslidar_driver::scan_geometry(9, true).bins == 6001);
    for (int hz = 6; hz <= 12; ++hz)
        for (bool high : {false, true})
            check(window(sweep, lslidar_driver::scan_geometry(hz, high).bins).has_value());
    for (auto invalid : {0, 449, 541, 9001, 65535}) check(!window(sweep, invalid));

    SweepOrder order;
    check(order.accept(sweep, 100));
    check(!order.accept(sweep, 101));
    sweep.circle = 100;
    check(!order.accept(sweep, 99));
    check(order.accept(sweep, 110));
    sweep.source = "b";
    sweep.circle = 1;
    check(order.accept(sweep, 120));
    sweep.source = "a";
    sweep.circle = 101;
    check(!order.accept(sweep, 130));
    order.rewind_clock();
    sweep.source = "b";
    sweep.circle = 1;
    check(!order.accept(sweep, 10));
    sweep.circle = 2;
    check(order.accept(sweep, 20));
}

int main() {
    test_single_sweep();
    test_recorded_history();
    test_projection_and_identity();
    test_observation();
    test_deadband();
    test_delayed_measurement();
    test_stationary_and_reverse();
}
