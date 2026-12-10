#pragma once

#include "geometry_tracker.hpp"

namespace minimal_vehicle::native {

// Initial tuning values for the WHEELTEC chassis with an N10 Plus.
// The digest identifies this preset (comma-separated ID and values in order),
// pending a measured calibration record.
inline const GeometryProfile n10plus_geometry_profile{
    "n10plus-wheeltec-v1",
    "28c71888889672ca60f452e1444bb5be75d321d611e45effe12bd7d7a65a18f8",
    0.03,   // range_sigma_m
    0.01,   // odom_translation_error_m
    0.005,  // odom_yaw_error_rad
    0.015,  // max_scan_distortion_m
    0.08,   // cluster_gap_m
    0.015,  // cluster_gap_per_m
    0.22,   // stable_residual_m
    0.25,   // motion_residual_m
    0.80,   // min_common_fraction
    5,      // min_independent_frames
    0.5,    // min_span_s
    0.25,   // max_gap_s
};

}  // namespace minimal_vehicle::native
