#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>

namespace lslidar_driver {

// The mounting is static for a run. A firing and the chassis share the same
// acquisition pose, so this test precedes any motion to the circle-end frame.
class BodyFilter {
public:
    // [length_m, width_m, tx_m, ty_m, Rxx, Rxy, Ryx, Ryy] from the startup TF chain.
    static std::optional<BodyFilter> from_parameters(const std::vector<double>& values) {
        if (values.size() != 8 || values[0] <= 0 || values[1] <= 0 ||
            !std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); }))
            return std::nullopt;
        // A projected 3-D rotation has singular values 1 and |cos(tilt)|.
        // Reject a malformed projection before it can collapse all hits onto the origin.
        const double a = std::hypot(values[4]+values[7], values[5]-values[6]);
        const double b = std::hypot(values[4]-values[7], values[5]+values[6]);
        if (std::abs((a+b)*.5 - 1) > 1e-9) return std::nullopt;
        return BodyFilter(values);
    }

    bool contains(double angle, std::uint16_t raw_mm) const {
        const double x = raw_mm * std::cos(angle), y = raw_mm * std::sin(angle);
        return std::abs(tx_ + xx_*x + xy_*y) <= half_length_ &&
               std::abs(ty_ + yx_*x + yy_*y) <= half_width_;
    }

private:
    // Compare in raw millimetres without rounding the measured bounds or adding padding.
    explicit BodyFilter(const std::vector<double>& v)
        : half_length_(500*v[0]), half_width_(500*v[1]), tx_(1000*v[2]), ty_(1000*v[3]),
          xx_(v[4]), xy_(v[5]), yx_(v[6]), yy_(v[7]) {}

    double half_length_, half_width_, tx_, ty_, xx_, xy_, yx_, yy_;
};

}  // namespace lslidar_driver
