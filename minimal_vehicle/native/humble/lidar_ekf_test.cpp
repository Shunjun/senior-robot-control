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
    check(!filter.scan({1, 100000001, {0, 0, 0}, {}}, Pose{}));
    for (int i = 1; i <= 25; ++i) {
        int64_t t = i*10000000;
        filter.wheel(t, 1, 0, 0);
        check(filter.gyro(t, 0));
    }
    const double prior = filter.covariance[0];
    check(filter.scan({110000000, 210000000, {.5, 0, 0}, {}}, Pose{}));
    check(std::abs(filter.pose.x-.19) < 1e-10);
    check(filter.covariance[0] >= 0 && filter.covariance[0] < prior);
    const double posterior = filter.pose.x;
    check(!filter.scan({210000000, 250000000, {10, 0, 0}, {}}, Pose{}));
    check(filter.pose.x == posterior);
    check(filter.bias() == 0);
}

void test_display_yaw_ignores_scan_correction() {
    LidarEkf filter;
    DisplayYaw display;
    const auto now = std::chrono::steady_clock::time_point{};
    for (int64_t stamp : {100000000, 200000000, 300000000}) {
        filter.wheel(stamp, 0, 0, 0);
        check(filter.gyro(stamp, .5));
        display.observe(stamp, filter.rates.wz, now);
    }
    const auto prior = filter.pose.yaw;
    check(filter.scan({100000000, 200000000, {0, 0, -.5}, {}}, Pose{}));
    check(std::abs(filter.pose.yaw-prior) > .01);
    check(std::abs(display.read(300000000, now).value().rad-.1) < 1e-12);
    check(filter.gyro(400000000, -.25));
    display.observe(400000000, filter.rates.wz, now);
    check(std::abs(display.read(400000000, now).value().rad-.075) < 1e-12);
}

void test_stationary_and_reverse() {
    LidarEkf filter;
    double baseline = 0;
    int64_t t = 1;
    filter.wheel(t, 0, 0, 0);
    check(filter.gyro(t, .15*degree));
    auto tick = [&](double raw) {
        t += 10000000;
        filter.wheel(t, 0, 0, 0);
        check(filter.gyro(t, raw));
    };
    for (int i = 1; i <= 12000; ++i) {
        double raw = (.15+.05*i/12000)*degree;
        baseline += raw*.01;
        tick(raw);
        if (i == 1) check(filter.rates.wz == raw);
        if (i%10 == 0) {
            ScanMotion scan{t-100000000, t, {0, 0, 0}, {}};
            check(filter.scan(scan, Pose{}) == (i%20 == 10));
            check(!filter.scan(scan, Pose{}));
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
        degraded.wheel(now, 0, 0, 0);
        check(degraded.gyro(now, .25*degree));
        check(degraded.bias() == learned && degraded.rates.wz > 0);
    }
    for (double direction : {1., -1.}) {
        for (int i = 0; i < 10; ++i) tick(learned+direction*.15*degree);
        filter.scan({t-100000000, t, {0, 0, direction*.15*degree}, {}}, Pose{});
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
        filter.wheel(t, 1, 0, 0);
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
    const auto prior = filter.freeze_prediction(w.oldest, w.latest, second.end_time);
    check(prior && prior->points.back().position_uncertainty > 0 &&
          prior->points.back().yaw_uncertainty > 0);
    const auto frame = fusion.process(filter, matcher, second, w, mount, compensate);
    check(frame && frame->motion && frame->result->prediction_version == prior->version);
    check(std::abs(frame->motion->rates.vy+.005) < 1e-9);
    check(std::abs(frame->motion->cov[8]-1e-4) < 1e-9);
    const auto after = filter.freeze_prediction(w.oldest, w.latest, second.end_time);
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
        filter.wheel(stamp, i <= 5 ? 1 : 0, 0, 0);
        check(filter.gyro(stamp, 0));
    }
    const auto before = filter.freeze_prediction(1700000000., 1700000000.1);
    check(before && before->points.size() == 11);
    check(std::abs(before->points[2].pose.x-.02) < 1e-10);
    check(std::abs(before->points[8].pose.x-.05) < 1e-10);
    check(filter.scan({epoch, epoch+100000000, {.1, 0, 0}, {}}, Pose{}));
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
    clear.packet = 2;
    clear.echo = 0;
    clear.raw_mm = 0;
    clear.start_angle = 9000;
    clear.end_angle = 9950;
    clear.angle = -90*degree;
    clear.time = clear.received_at;
    clear.time_uncertainty = .003;
    clear.state = deskew::State::clear;
    auto second = clear;
    second.echo = 1;
    auto unknown = near;
    unknown.state = deskew::State::unknown;
    unknown.raw_mm = 100;
    auto uncovered = near;
    uncovered.time_uncertainty = .1;
    uncovered.raw_mm = 50;
    deskew::Sweep sweep{"a", 99, .1, {far, near, clear, second, unknown, uncovered}};
    const deskew::Prediction p{1, {{.01, {}}, {.1, {}}}};
    const auto result = deskew::compensate(sweep, p, {.1, 0, 0});
    check(result->beams.size() == 6 && result->beams[1].raw.echo == 1);
    check(result->beams[2].state == deskew::State::clear);
    check(result->beams[3].geometry_valid && result->beams[3].endpoint.y == -5);
    check(!result->beams[5].geometry_valid && result->beams[5].raw.state == deskew::State::hit);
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

void test_split_reference_noise() {
    LidarEkf filter;
    for (int i = 1; i <= 3; ++i) {
        filter.wheel(i*100000000, 1, 0, 0);
        check(filter.gyro(i*100000000, .4));
    }
    const auto global = filter.covariance;
    // Circle ends 40 ms into the second interval, before a late receipt.
    const auto frozen = filter.freeze_prediction(.1, .3, .24);
    check(frozen && frozen->relative_to == .24 && filter.covariance == global);
    const auto anchor = deskew::sample(*frozen, .24);
    check(anchor && anchor->position_uncertainty == 0 && anchor->yaw_uncertainty == 0);
    const double yaw_rate_sigma = std::sqrt(filter.twist_cov[8]);
    for (auto [time, dt] : {std::pair{.2, .04}, {.3, .06}}) {
        const auto point = deskew::sample(*frozen, time);
        const double turn = dt*yaw_rate_sigma;
        const double translation = dt*std::sqrt(filter.twist_cov[0]+filter.twist_cov[4]);
        check(point && std::abs(point->yaw_uncertainty-turn) < 1e-12);
        check(std::abs(point->position_uncertainty-std::hypot(translation, .5*dt*turn)) < 1e-12);
    }
    // Each gyro interval contributes independently across the earlier 140 ms.
    check(std::abs(frozen->points.front().yaw_uncertainty-
                   yaw_rate_sigma*std::hypot(.1, .04)) < 1e-12);
}

void test_stationary_sweep_uncertainty() {
    LidarEkf filter;
    double initial_error = 0, initial_global = 0;
    for (int i = 1; i <= 360000; ++i) {
        const int64_t t = i*10000000LL;
        filter.wheel(t, 0, 0, 0);
        check(filter.gyro(t, 0));
        if (i > 10 && i%10 == 0) filter.scan({t-100000000, t, {0, 0, 0}, {}}, Pose{});
        if (i != 100 && i != 6000 && i != 12000 && i != 60000 && i != 360000) continue;
        const double end = i*.01;
        const auto prediction = filter.freeze_prediction(end-.13, end);
        check(prediction.has_value());
        deskew::Beam b;
        b.state = deskew::State::hit;
        b.raw_mm = 3000;
        b.received_at = end-.05;
        b.time = end-.052;
        b.time_uncertainty = .003;
        const auto result = deskew::compensate({"probe", 1, end, {b}}, *prediction, {});
        const auto& hit = result->beams.at(0);
        check(hit.geometry_valid && hit.yaw_uncertainty > 0);
        if (i == 100) {
            initial_error = hit.position_uncertainty;
            initial_global = filter.covariance[0];
        }
        // Even at rest, five full wheel intervals carry process noise.
        check(hit.position_uncertainty >= std::sqrt(5*.005*.01*.01));
        check(std::abs(hit.position_uncertainty-initial_error) < 1e-4);
    }
    check(filter.covariance[0] > 1000*initial_global);
}

// The Humble fixture rotates the offset laser continuously while it scans
// the room. Generate physical ranges independently of the body projection.
deskew::Sweep room_sweep(int index, double yaw, double turn, deskew::Pose mount) {
    constexpr double pi = 3.141592653589793;
    deskew::Sweep sweep{"room", uint64_t(index+1), 1.+index*.125, {}};
    for (int i = 0; i < 720; ++i) {
        deskew::Beam beam;
        const double age = (719-i)/720.;
        beam.angle = -2*pi*i/720.;
        beam.time = sweep.end_time-age*.125;
        beam.received_at = sweep.end_time-(44-i/16)*.125/45;
        const double heading = yaw-turn*age;
        const double x = mount.x*std::cos(heading)-mount.y*std::sin(heading);
        const double y = mount.x*std::sin(heading)+mount.y*std::cos(heading);
        const double dx = std::cos(heading+beam.angle), dy = std::sin(heading+beam.angle);
        const double wall_x = dx > 0 ? 3.1 : -2.3, wall_y = dy > 0 ? 2.7 : -2.;
        const double distance = std::min(dx ? (wall_x-x)/dx : INFINITY,
                                         dy ? (wall_y-y)/dy : INFINITY);
        beam.raw_mm = std::lround(distance*1000);
        beam.state = deskew::State::hit;
        sweep.beams.push_back(beam);
    }
    return sweep;
}

void test_yaw_residual_support() {
    const deskew::Pose mount{.15699, .00201, 0};
    const deskew::Prediction still{1, {{.75, {}}, {1., {}}}};
    auto hits = [&](double yaw, HitBins& selected) {
        const auto result = deskew::compensate(room_sweep(0, yaw, 0, mount), still, mount);
        return project_hits(*result, 675, &selected);
    };
    HitBins reference, rotated;
    const auto scan = hits(0, reference);
    hits(.008, rotated);
    // Both acquisitions have zero angular velocity. Only the geometry
    // differentiates a turn between scans from no motion at all.
    check(yaw_residual(reference, reference, scan, {}) == 0);
    check(std::abs(yaw_residual(reference, rotated, scan, {})-.008) < .0002);
    check(std::abs(yaw_residual(reference, reference, scan, {.01, -.01, 0})) < .0002);
    check(std::abs(yaw_residual(reference, rotated, scan, {.01, -.01, 0})-.008) < .0002);
    check(yaw_residual(reference, rotated, scan, {0, 0, -.02}) == 0);
    for (size_t i = 0; i < reference.size(); i += 3) reference[i].valid = false;
    check(!local_fit(reference, rotated, scan, {}));
    check(yaw_residual(reference, rotated, scan, {}) == 0);
}

void test_qualified_yaw_steps() {
    // Recorded qualified Karto increments from the Humble run. No Karto
    // dependency in this test; replay its output at the matcher boundary.
    struct Replay {
        double turn = 0;
        int calls = 0;
        void reset() {}
        sm::MatchResult update(const sm::LaserScan&) {
            sm::MatchResult r;
            if (calls++ == 0) r.reason = "initializing";
            else {
                r.valid = true;
                r.sensor_delta.yaw = turn;
                r.covariance[0] = r.covariance[4] = r.covariance[8] = 1e-4;
            }
            return r;
        }
    } replay;
    const deskew::Pose mount{.15699, .00201, 0};
    LidarEkf filter;
    SweepFusion fusion;
    double yaw = 0;
    int index = 0;
    filter.wheel(875000000, 0, 0, 0);
    check(filter.gyro(875000000, .064));
    auto step = [&](double turn, double matched) {
        if (index) yaw += turn;
        const auto raw = room_sweep(index, yaw, turn, mount);
        const auto w = *window(raw, 675);
        filter.wheel(w.end_ns, 0, 0, 0);
        check(filter.gyro(w.end_ns, turn/.125));
        replay.turn = matched;
        const auto frame = fusion.process(filter, replay, raw, w, mount);
        ++index;
        check(frame && replay.calls == index);
        if (index == 1) return;
        check(frame->motion && frame->match.sensor_delta.yaw == matched);
        const auto& motion = *frame->motion;
        std::cerr << "room " << index << " matched " << matched/.125
                  << " observed " << motion.rates.wz << " expected " << turn/.125 << '\n';
        check(std::abs(motion.rates.wz-turn/.125) < .05);
        if (!turn) check(std::abs(motion.rates.wz) < .05*degree);
        check(motion.cov[8] >= 1e-4/(.125*.125)-1e-10);
    };
    for (double rate : {0., .08, .08, .08, 0., .08, .04, .08, .08, .08, .08, 0., .08})
        step(.008, rate*.125);
    step(.002, .005);
    step(0, 0);
    step(-.008, 0);
    step(-.013, -.015);
    step(0, -.005);
    step(0, 0);
}

void test_high_bias() {
    struct ZeroMatcher {
        int calls = 0;
        void reset() {}
        sm::MatchResult update(const sm::LaserScan&) {
            sm::MatchResult r;
            r.valid = calls++ > 0;
            if (!r.valid) r.reason = "initializing";
            r.covariance[0] = r.covariance[4] = r.covariance[8] = 1e-4;
            return r;
        }
    } matcher;
    LidarEkf filter;
    SweepFusion fusion;
    DisplayYaw display;
    const auto now = std::chrono::steady_clock::time_point{};
    const deskew::Pose mount{.15699, .00201, 0};
    constexpr double mean = .493893;
    int index = 0;
    double first = 0, settled = 0;
    for (int i = -3; i <= 280; ++i) {
        const int64_t t = 1000000000LL+i*50000000LL;
        filter.wheel(t, 0, 0, 0);
        const auto before = filter.pose.yaw;
        check(filter.gyro(t, (mean+(i%2 ? .019889 : -.019889))*degree));
        if (i < 0) continue;
        display.observe(t, filter.rates.wz, now);
        check(std::abs(filter.pose.yaw-before-.05*filter.rates.wz) < 1e-12);
        while (index*125000000LL <= t-1000000000LL) {
            const auto sweep = room_sweep(index++, 0, 0, mount);
            check(fusion.process(filter, matcher, sweep, *window(sweep, 675), mount).has_value());
        }
        if (!first && filter.bias()) first = i*.05;
        if (i == 25) settled = display.read(t, now)->rad;
    }
    const auto angle = display.read(15000000000LL, now)->rad;
    std::cerr << "14s display " << angle/degree << " bias " << filter.bias()/degree
              << " first " << first << " drift after 1.25s " << (angle-settled)/degree << '\n';
    check(index == 113 && matcher.calls == index);
    check(first > 0 && first <= 1 && std::abs(filter.bias()/degree-mean) < .01);
    check(angle == settled);
    // Roll the body slowly with zero wheel rates and a zero matcher grid step.
    const double learned = filter.bias();
    for (int k = 1; k <= 16; ++k) {
        const double turn = .15*degree*.125;
        const auto sweep = room_sweep(index++, k*turn, turn, mount);
        const auto w = *window(sweep, 675);
        filter.wheel(w.end_ns, 0, 0, 0);
        check(filter.gyro(w.end_ns, learned+.15*degree));
        check(fusion.process(filter, matcher, sweep, w, mount).has_value());
        check(filter.bias() == learned);
        if (k > 1) check(std::abs(filter.rates.wz/degree-.15) < 1e-9);
    }
}

void test_bias_evidence() {
    LidarEkf filter;
    int64_t t = 1000000000;
    filter.wheel(t, 0, 0, 0);
    check(filter.gyro(t, .6*degree));
    auto step = [&](double raw, std::optional<Rates> wheel, std::optional<Pose> delta) {
        t += 100000000;
        if (wheel) filter.wheel(t, wheel->vx, wheel->vy, wheel->wz);
        check(filter.gyro(t, raw*degree));
        const ScanMotion scan{t-100000000, t, {}, {}};
        filter.scan(scan, delta);
        const double saved = filter.bias();
        check(!filter.scan(scan, delta) && filter.bias() == saved);
    };
    for (int i = 0; i < 15; ++i) step(.6, std::nullopt, Pose{});
    check(filter.bias() == 0);
    for (int i = 0; i < 10; ++i) step(.6, Rates{}, Pose{});
    const double saved = filter.bias();
    check(std::abs(saved/degree-.6) < 1e-9);
    for (int i = 0; i < 10; ++i) {
        step(.75, Rates{0, 0, .15*degree}, Pose{});
        check(std::abs(filter.rates.wz/degree-.15) < 1e-9);
    }
    for (int i = 0; i < 10; ++i) step(.75, Rates{0, .01, 0}, Pose{});
    for (int i = 0; i < 10; ++i) step(.75, Rates{}, Pose{0, 0, .015*degree});
    for (int i = 0; i < 10; ++i) step(.75, Rates{}, Pose{.001, 0, 0});
    for (int i = 0; i < 10; ++i) step(.75, Rates{}, std::nullopt);
    for (int i = 0; i < 10; ++i) step(.75, Rates{0, 0, NAN}, Pose{});
    for (int i = 0; i < 15; ++i) step(.75, std::nullopt, Pose{});
    for (int i = 0; i < 10; ++i) step(i%2 ? 1.5 : .75, Rates{}, Pose{});
    check(filter.bias() == saved);
    for (int i = 0; i < 30; ++i) step(.75, Rates{}, Pose{});
    check(std::abs(filter.bias()/degree-.75) < .001 && filter.rates.wz == 0);
    // A delayed fifth interval cannot finish learning after wheels start moving.
    const auto parked = filter.bias();
    for (int i = 0; i < 4; ++i) step(.6, Rates{}, Pose{});
    check(filter.gyro(t+100000000, .6*degree));
    filter.wheel(t+150000000, 0, 0, -.15*degree);
    filter.scan({t, t+100000000, {}, {}}, Pose{});
    check(filter.bias() == parked);
    t += 200000000;
    for (int i = 0; i < 10; ++i) {
        filter.wheel(t+10000000, 0, 0, -.15*degree);
        step(.6, Rates{}, Pose{});
        check(filter.bias() == parked && filter.rates.wz < 0);
    }
}

int main() {
    test_bias_evidence();
    test_high_bias();
    test_yaw_residual_support();
    test_qualified_yaw_steps();
    test_split_reference_noise();
    test_stationary_sweep_uncertainty();
    test_single_sweep();
    test_recorded_history();
    test_projection_and_identity();
    test_observation();
    test_deadband();
    test_delayed_measurement();
    test_display_yaw_ignores_scan_correction();
    test_stationary_and_reverse();
}
