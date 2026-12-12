#include "lidar_ekf.hpp"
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

int main() {
    test_observation();
    test_deadband();
    test_delayed_measurement();
    test_stationary_and_reverse();
}
