#pragma once

#include "fixed_raster.hpp"
#include "geometry_tracker.hpp"

#include <cmath>
#include <random>
#include <string>
#include <vector>

namespace synthetic {
using namespace minimal_vehicle::native;
constexpr double cell = .03;
constexpr unsigned seed = 3773046;

struct Target {
    std::string segment;
    Point point, normal;
    unsigned visible_from = 0;
};

struct Circle {
    GeometryScan scan;
    Point truth;
    AnchorPose2D drift;
    bool registration;
};

struct Trace {
    std::string name;
    std::vector<Target> targets;
    std::vector<Circle> circles;
};

inline Point project(AnchorPose2D t, Point p) {
    const double c = std::cos(t.yaw), s = std::sin(t.yaw);
    return {t.translation.x + c*p.x - s*p.y, t.translation.y + s*p.x + c*p.y};
}

inline AnchorPose2D inverse(AnchorPose2D t) {
    return {project({{}, -t.yaw}, {-t.translation.x, -t.translation.y}), -t.yaw};
}

// Synthetic cell_evidence_test TrackingRoom relative to a cell-centred origin,
// plus grid_surface_test corner arms and a later extension.
inline std::vector<Target> surfaces(const std::string& name) {
    std::vector<Target> targets;
    for (int i = 0; i < 100; ++i) {
        const double x = .015 + cell*i;
        if (name == "moving" || name == "wall") {
            targets.push_back({"right", {4.815, x-6}, {1, 0}});
        } else if (name == "corridor") {
            targets.push_back({"lower", {x-1.5, -1.485}, {0, -1}});
        } else if (name == "arc") {
            targets.push_back({"straight", {4.005, x-3}, {1, 0}});
        }
    }
    for (int i = 0; i < 100; ++i) {
        const double x = .015 + cell*i;
        if (name == "moving") targets.push_back({"top", {x+3, 5.715}, {0, 1}});
        if (name == "corridor") targets.push_back({"upper", {x-1.5, 1.515}, {0, 1}});
        if (name == "arc") {
            const double a = cell*i/2;
            targets.push_back({"curve", {2.005+2*std::cos(a), .015+2*std::sin(a)},
                               {std::cos(a), std::sin(a)}});
        }
    }
    if (name == "corner") {
        for (int i = 0; i <= 30; ++i)
            targets.push_back({"vertical", {4.005, .015+cell*i}, {1, 0}});
        for (int i = 1; i <= 40; ++i)
            targets.push_back({i <= 20 ? "arm" : "extension", {4.005+cell*i, .915},
                               {0, 1}, i <= 20 ? 0u : 16u});
        for (int i = -3; i <= 3; ++i) {
            const double a = .3*i;
            targets.push_back({"pillar", {2.115-.1*std::cos(a), -1.185+.1*std::sin(a)},
                               {-std::cos(a), std::sin(a)}, 16});
        }
    }
    return targets;
}

inline Trace generate(const std::string& name) {
    Trace trace{name, surfaces(name), {}};
    std::mt19937 random(seed);
    for (unsigned i = 0; i < 32; ++i) {
        const auto stamp = (i+1)*100'000'000ULL;
        GeometryScan scan{{{"boot", "laser", 1, 1}, i+1, stamp, "epoch", {}, {}},
                          stamp, stamp, 0, "boot", "laser", {}};
        const Point body{.015 + (name == "moving" ? .06*i : 0.), .015};
        AnchorPose2D drift{};
        if (i >= 8) {
            if (name == "moving") drift = {{.06, -.05}, .008};
            if (name == "wall") drift = {{.07, .03}, 0};
            if (name == "corridor") drift = {{0, .045}, .008};
            if (name == "arc") drift = {{.019*std::sin(i*.5), .012*std::cos(i*.5)}, .002};
        }
        const Point origin = project(drift, body);
        for (const auto& target : trace.targets) {
            if (target.visible_from > i) continue;
            const auto j = scan.beams.size();
            if (name == "corridor" && i >= 8 && i < 20 && j >= 120 && j < 150) {
                scan.beams.push_back({j, BeamKind::invalid, origin, std::nullopt});
                continue;
            }
            Point p = target.point;
            if (name == "arc") {
                const double noise = .013*(2.*random()/random.max()-1);
                const double r = std::hypot(p.x-body.x, p.y-body.y);
                p = {p.x + noise*(p.x-body.x)/r, p.y + noise*(p.y-body.y)/r};
            }
            scan.beams.push_back({j, BeamKind::hit, origin, project(drift, p)});
        }
        trace.circles.push_back({std::move(scan), body, drift, i%12 == 0});
    }
    return trace;
}
}  // namespace synthetic
