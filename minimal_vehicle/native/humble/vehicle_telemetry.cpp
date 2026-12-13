#include "vehicle_telemetry.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>

namespace minimal_vehicle::telemetry {
namespace {
constexpr std::int64_t second_ns = 1000000000;
Pose compose_pose(const Pose& a, const Pose& b) {
    const auto c = std::cos(a.yaw), s = std::sin(a.yaw);
    return {a.x + c*b.x - s*b.y, a.y + s*b.x + c*b.y,
            std::atan2(std::sin(a.yaw+b.yaw), std::cos(a.yaw+b.yaw))};
}
Pose inverse_pose(const Pose& a) {
    const auto c = std::cos(a.yaw), s = std::sin(a.yaw);
    return {-c*a.x-s*a.y, s*a.x-c*a.y, -a.yaw};
}
// JSON strings must escape control characters too (std::quoted alone is insufficient).
void quoted(std::ostream& out, const std::string& value) {
    out << '"';
    for (unsigned char c : value) {
        if (c == '"' || c == '\\') out << '\\' << c;
        else if (c < 32) out << "\\u" << std::hex << std::setw(4) << std::setfill('0')
                            << static_cast<unsigned>(c) << std::dec << std::setfill(' ');
        else out << c;
    }
    out << '"';
}
void number(std::ostream& out, std::optional<double> value) {
    // JSON has no NaN/Inf token: preserve an unrepresentable number as absent,
    // without rejecting the sample, changing its reason or resetting matcher state.
    if (value && std::isfinite(*value)) out << *value;
    else out << "null";
}
}
Rates body_rates(const Pose& delta, const Pose& installation, double dt) {
    return body_rates(delta, installation, installation, dt);
}
Rates body_rates(const Pose& delta, const Pose& start, const Pose& end, double dt) {
    const auto body = compose_pose(compose_pose(start, delta), inverse_pose(end));
    // Stable continuous SE(2) logarithm, not a small-angle rejection threshold.
    const double theta = body.yaw;
    const double a = std::abs(theta) < 1e-8 ? 1-theta*theta/6 : std::sin(theta)/theta;
    const double b = std::abs(theta) < 1e-8 ? theta/2 : (1-std::cos(theta))/theta;
    const double denominator = (a*a+b*b)*dt;
    return {(a*body.x+b*body.y)/denominator,
            (-b*body.x+a*body.y)/denominator, theta/dt};
}
Attitude body_attitude(std::int64_t stamp, std::string frame,
                       const std::array<double,4>& q, const std::array<double,4>& installation) {
    // Hamilton product q * conjugate(installation); scale cancels in RPY conversion.
    const auto& b = installation;
    const double x = -q[3]*b[0]+q[0]*b[3]-q[1]*b[2]+q[2]*b[1];
    const double y = -q[3]*b[1]+q[0]*b[2]+q[1]*b[3]-q[2]*b[0];
    const double z = -q[3]*b[2]-q[0]*b[1]+q[1]*b[0]+q[2]*b[3];
    const double w = q[3]*b[3]+q[0]*b[0]+q[1]*b[1]+q[2]*b[2];
    const double norm = x*x+y*y+z*z+w*w;
    return {stamp, std::move(frame), std::asin(std::clamp(2*(w*y-z*x)/norm, -1.0, 1.0)),
            std::atan2(2*(w*x+y*z), norm-2*(x*x+y*y))};
}
void DisplayYaw::observe(std::int64_t stamp_ns, double wz, Time received) {
    if (stamp_ns <= yaw_.stamp_ns || !std::isfinite(wz)) return;
    const auto elapsed_ns = stamp_ns - yaw_.stamp_ns;
    // Use the gyro prediction's right endpoint. Keep accumulated turns across gaps.
    if (yaw_.stamp_ns && elapsed_ns <= second_ns &&
        received - received_ <= std::chrono::seconds(1)) {
        const auto next = yaw_.rad + wz * (elapsed_ns * 1e-9);
        if (!std::isfinite(next)) {
            rewind_clock();
            return;
        }
        yaw_.rad = next;
    }
    yaw_.stamp_ns = stamp_ns;
    received_ = received;
}

std::optional<ImuYaw> DisplayYaw::read(std::int64_t now_ns, Time now) const {
    if (!yaw_.stamp_ns || now_ns < yaw_.stamp_ns || now_ns - yaw_.stamp_ns >= second_ns ||
        now - received_ >= std::chrono::seconds(1)) return std::nullopt;
    return yaw_;
}

std::string encode(const Sample& s) {
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(17) << "{\"schema\":1,\"source_id\":";
    quoted(out, s.source_id);
    out << ",\"sequence\":" << s.sequence << ",\"body_frame\":";
    quoted(out, s.body_frame);
    out << ",\"linear_unit\":\"m/s\",\"angular_unit\":\"rad/s\",\"attitude_unit\":\"rad\","
           "\"interval_start_ns\":";
    if (s.start_ns) quoted(out, std::to_string(*s.start_ns)); else out << "null";
    out << ",\"interval_end_ns\":"; quoted(out, std::to_string(s.end_ns));
    out << ",\"valid\":" << (s.valid ? "true" : "false") << ",\"reason\":";
    quoted(out, s.reason);
    out << ",\"vx_mps\":"; number(out, s.rates ? std::optional<double>(s.rates->vx) : std::nullopt);
    out << ",\"vy_mps\":"; number(out, s.rates ? std::optional<double>(s.rates->vy) : std::nullopt);
    out << ",\"wz_rad_s\":"; number(out, s.rates ? std::optional<double>(s.rates->wz) : std::nullopt);
    out << ",\"imu_stamp_ns\":";
    if (s.attitude) quoted(out, std::to_string(s.attitude->stamp_ns)); else out << "null";
    out << ",\"imu_frame\":";
    if (s.attitude) quoted(out, s.attitude->frame); else out << "null";
    out << ",\"pitch_rad\":"; number(out, s.attitude ? std::optional<double>(s.attitude->pitch) : std::nullopt);
    out << ",\"roll_rad\":"; number(out, s.attitude ? std::optional<double>(s.attitude->roll) : std::nullopt);
    out << ",\"imu_yaw\":";
    if (s.imu_yaw && s.imu_yaw->stamp_ns > 0 && std::isfinite(s.imu_yaw->rad)) {
        out << "{\"stamp_ns\":\"" << s.imu_yaw->stamp_ns << "\",\"rad\":" << s.imu_yaw->rad << '}';
    } else out << "null";
    out << '}';
    return out.str();
}
}
