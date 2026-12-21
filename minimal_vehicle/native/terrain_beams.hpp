#pragma once
#include "depth_surface.hpp"
#include <lslidar_driver/deskew/deskew.hpp>
#include <lslidar_driver/body_filter.hpp>

namespace minimal_vehicle::telemetry {
namespace deskew = lslidar_driver::deskew;

struct TerrainInput {
    const depth::History& poses;
    const depth::Window& window;
    depth::Pose mount;
    std::optional<lslidar_driver::BodyFilter> filter{};
    double min_range=.15; // N10Plus driver default, overridable with its min_range
};

// One entry per raw echo, including invalid and unselected ones. Prefixes
// are half-open horizontal metres from the projected sensor, never ranges
// from the body. Zero grants no evidence. No field authorizes traversability.
struct BeamDecision {
    bool body_return=false, lidar_only=false;
    bool selected=false, attitude=false, ground=false;
    bool match=false, hit=false, obstacle=false;
    double free_m=0, revoke_m=0;
    depth::Time stamp=0, datum=0;
    std::uint64_t generation=0;
};

std::optional<lslidar_driver::BodyFilter> installed_filter(const std::vector<double>&,depth::Pose);

struct TerrainResult {
    std::shared_ptr<const deskew::Result> geometry;
    std::vector<BeamDecision> decisions;
};
TerrainResult classify(const deskew::Sweep&, const deskew::Prediction&, const TerrainInput&);
}
