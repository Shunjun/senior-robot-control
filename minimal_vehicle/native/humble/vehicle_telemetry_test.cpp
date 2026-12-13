#include "vehicle_telemetry.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
using namespace minimal_vehicle::telemetry;
namespace {
void near(double a, double b) {
    if (!std::isfinite(a) || !std::isfinite(b) || std::abs(a-b) > 1e-10)
        throw std::runtime_error("formula mismatch");
}
void test_display_yaw() {
    using namespace std::chrono_literals;
    const auto now = std::chrono::steady_clock::time_point{};
    constexpr int64_t epoch = 1700000000000000001LL;
    DisplayYaw yaw;
    if (yaw.read(epoch, now)) throw std::runtime_error("invented yaw");
    yaw.observe(epoch, 1., now);
    near(yaw.read(epoch, now).value().rad, 0);
    yaw.observe(epoch+125000003, .8, now);
    near(yaw.read(epoch+125000003, now).value().rad, .1000000024);
    yaw.observe(epoch+125000003, 20., now);
    yaw.observe(epoch+100000000, 20., now);
    yaw.observe(epoch+150000000, std::numeric_limits<double>::infinity(), now);
    const int64_t t = epoch+175000003;
    yaw.observe(t, -.4, now);
    near(yaw.read(t, now).value().rad, .0800000024);
    if (yaw.read(t, now+1s) || yaw.read(t+1000000000, now))
        throw std::runtime_error("expired yaw");
    yaw.observe(t+1000000000, .2, now+1s);
    near(yaw.read(t+1000000000, now+1s).value().rad, .2800000024);
    yaw.observe(t+2000000001, .2, now+2s);
    near(yaw.read(t+2000000001, now+2s).value().rad, .2800000024);
    yaw.observe(t+2010000001, .2, now+2s);
    near(yaw.read(t+2010000001, now+2s).value().rad, .2820000024);
    yaw.observe(t+2020000001, .2, now+4s);
    near(yaw.read(t+2020000001, now+4s).value().rad, .2820000024);
    yaw.rewind_clock();
    if (yaw.read(t, now+4s)) throw std::runtime_error("old yaw survived clock rewind");
    yaw.observe(100, 1., now+4s);
    near(yaw.read(100, now+4s).value().rad, .2820000024);
}
std::array<double,4> multiply(const std::array<double,4>& a, const std::array<double,4>& b) {
    return {a[3]*b[0]+a[0]*b[3]+a[1]*b[2]-a[2]*b[1],
            a[3]*b[1]-a[0]*b[2]+a[1]*b[3]+a[2]*b[0],
            a[3]*b[2]+a[0]*b[1]-a[1]*b[0]+a[2]*b[3],
            a[3]*b[3]-a[0]*b[0]-a[1]*b[1]-a[2]*b[2]};
}
}
int main() {
    test_display_yaw();
    // C2/C3/C4: independent SE2 exponential oracle, nonzero yaw and lever arm.
    const double theta = .17, dt = .127000003, vx = -.24, vy = .03;
    const double a = std::sin(theta)/theta, b = (1-std::cos(theta))/theta;
    const Pose body{dt*(a*vx-b*vy),dt*(b*vx+a*vy),theta};
    const auto rates = body_rates(body, {}, dt);
    near(rates.vx, vx); near(rates.vy, vy); near(rates.wz, theta/dt);
    const double x = .15699, y = .00201;
    // sensor delta = inverse(T_body_laser) * pure_body_rotation * T_body_laser.
    const Pose sensor{std::cos(theta)*x-std::sin(theta)*y-x,
                      std::sin(theta)*x+std::cos(theta)*y-y, theta};
    const auto rotation = body_rates(sensor, {x,y,0}, dt);
    near(rotation.vx, 0); near(rotation.vy, 0); near(rotation.wz, theta/dt);
    const double phi = .4;
    const Pose tilted_sensor{std::cos(phi)*sensor.x+std::sin(phi)*sensor.y,
                             -std::sin(phi)*sensor.x+std::cos(phi)*sensor.y, theta};
    const auto tilted = body_rates(tilted_sensor, {x,y,phi}, dt);
    near(tilted.vx, 0); near(tilted.vy, 0); near(tilted.wz, theta/dt);
    // Moving/non-unit-yaw installation endpoints: stationary body, changing sensor mount.
    const double mount_yaw = .4;
    const auto mounted = body_rates({.1,.02,mount_yaw}, {}, {.1,.02,mount_yaw}, dt);
    near(mounted.vx, 0); near(mounted.vy, 0); near(mounted.wz, 0);
    const auto stationary = body_rates({}, {x,y,.7}, dt);
    near(stationary.vx, 0); near(stationary.wz, 0);
    // C6: noncommuting installed roll and measured pitch/yaw rotation.
    const double roll = -.13, pitch = .23, yaw = .41;
    const auto target = multiply(multiply({0,0,std::sin(yaw/2),std::cos(yaw/2)},
                                         {0,std::sin(pitch/2),0,std::cos(pitch/2)}),
                                {std::sin(roll/2),0,0,std::cos(roll/2)});
    const std::array<double,4> installation{std::sin(.3),0,0,std::cos(.3)};
    const auto attitude = body_attitude(1700000000111111111LL,"gyro_link",multiply(target,installation),installation);
    near(attitude.pitch,pitch); near(attitude.roll,roll);
    // Print the actual native encoding for shared-contract integration tests.
    Sample sample;
    sample.source_id = "native-test"; sample.sequence = 1;
    sample.end_ns = 1700000000123456789LL;
    sample.reason = "initializing";
    std::cout << encode(sample) << '\n';
    sample.sequence++; sample.start_ns = 1700000000000000000LL;
    sample.rates = rates; sample.attitude = attitude;
    sample.imu_yaw = ImuYaw{1700000000111111113LL, 0};
    sample.valid = true; sample.reason = "qualified";
    std::cout << encode(sample) << '\n';
    sample.sequence++; sample.rates = body_rates({}, {}, dt);
    sample.imu_yaw = ImuYaw{1700000000111111114LL, -.25};
    std::cout << encode(sample) << '\n';
    sample.sequence++; sample.valid = false; sample.reason = "unobservable_geometry";
    sample.rates.reset(); sample.start_ns.reset();
    sample.imu_yaw.reset();
    std::cout << encode(sample) << '\n';
}
