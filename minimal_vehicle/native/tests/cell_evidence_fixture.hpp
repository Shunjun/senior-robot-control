#pragma once
#include "cell_evidence.hpp"
#include "n10plus_geometry_profile.hpp"
#include <stdexcept>
namespace cell_fixture {
using namespace minimal_vehicle::native;
void require(bool value, const char* message) {
    if (!value) throw std::runtime_error(message);
}

struct Episode {
    AnchorPose2D pose{{0, 0}, 0};
    StableGraphCut graph{1, "map", std::string(64, 'a'), {{"a", pose}}, {}};
    CellEvidence core{{0, 0}, {{-50, -100}, {220, 180}}, .03};
    GeometryScan scan{{{"boot", "laser", 1, 1}, 0, 0, "map", {}, {}}, 0, 0, 0, "boot", "laser", {}};

    Episode() { require(core.apply_graph(0, graph), "initial cell graph rejected"); }
    StableFrameStatus send(std::vector<GeometryBeam> beams, const GeometryProfile* profile = nullptr,
                           std::uint64_t delta = 100'000'000) {
        ++scan.key.sequence;
        scan.key.ros_stamp_ns += delta;
        scan.sample_steady_ns = scan.received_steady_ns = scan.key.ros_stamp_ns;
        scan.beams = std::move(beams);
        return core.consume(core.revision(), {graph.sequence, "a", pose}, scan, profile,
                            scan.sample_steady_ns, false).status;
    }
    void wall(Point origin, double x = 4.005, unsigned offset = 0, std::uint64_t delta = 100'000'000) {
        std::vector<GeometryBeam> beams;
        for (unsigned i = 0; i < 68; ++i)
            beams.push_back({i + offset, BeamKind::hit, origin, Point{x, .015 + .045 * i}});
        require(send(std::move(beams), &n10plus_geometry_profile, delta) == StableFrameStatus::applied,
                "wall frame rejected");
    }
};

}
