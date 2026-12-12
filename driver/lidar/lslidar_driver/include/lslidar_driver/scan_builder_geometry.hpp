#pragma once

#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace lslidar_driver {
struct ScanGeometry {
    static constexpr float pi = 3.14159265358979323846f;
    float increment;
    std::uint16_t bins;
};

//Compatible: preserve both vendor float roundings, including the final ceil
// after the high-precision scale. TimedSweep carries the actual /scan length.
inline ScanGeometry scan_geometry(int frequency, bool high_precision) {
    if (frequency < 6 || frequency > 12)
        throw std::invalid_argument("N10Plus frequency outside [6,12]");
    constexpr float span = 2 * ScanGeometry::pi;
    const int points = static_cast<int>(std::ceil(5400.0f / frequency));
    float increment = span / points;
    if (high_precision) increment *= 0.1;
    return {increment, static_cast<std::uint16_t>(std::ceil(span / increment))};
}

inline bool supported_projection_bins(std::uint16_t bins) {
    for (int hz = 6; hz <= 12; ++hz) {
        if (bins == scan_geometry(hz, false).bins || bins == scan_geometry(hz, true).bins)
            return true;
    }
    return false;
}
}  // namespace lslidar_driver
