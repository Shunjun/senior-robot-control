#include "adaptive_trajectory.hpp"
#include "cell_evidence.hpp"
#if __has_include(<map_write.hpp>)
#include <map_write.hpp>
#endif
#include "n10plus_geometry_profile.hpp"
#ifdef FIT_DIAGNOSTIC
#include <chrono>
namespace diagnostic {
struct Costs {
    double read = 0, scales = 0, iterations = 0, add = 0, solve = 0;
};
inline Costs costs;
struct Timer {
    double& value;
    std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
    ~Timer() {
        value += std::chrono::duration<double, std::micro>(
            std::chrono::steady_clock::now()-start).count();
    }
};
}
#endif
#include "tracking_consistency.hpp"

#include <algorithm>
#include <chrono>
#include <ctime>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <sys/resource.h>

namespace {
using namespace synthetic;
using Clock = std::chrono::steady_clock;

double elapsed(Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(Clock::now()-start).count();
}

AnchorPose2D compose(AnchorPose2D a, AnchorPose2D b) {
    return {project(a, b.translation), a.yaw+b.yaw};
}

// Independent of the candidate's map writes. No support for unrevealed geometry.
FixedGrid reference(const Trace& trace) {
    FixedGrid grid{{{-250,-250},{250,250}}, {-7.5,-7.5}, 1, std::vector<std::uint8_t>(250000, 1)};
    for (const auto& t : trace.targets) {
        if (t.visible_from) continue;
        const auto x = static_cast<unsigned>((t.point.x-grid.origin.x)/cell);
        const auto y = static_cast<unsigned>((t.point.y-grid.origin.y)/cell);
        grid.pixels.at(y*500+x) = 4;
    }
    return grid;
}

struct Episode {
    MappingEvidence map;
    TrackingConsistency tracker;
    LocalConfirmation confirmation;
    AnchorPose2D bridge{}, basis{};
    std::string anchor;
    unsigned registered = 0, isolated = 0, commits = 0, written_hits = 0, updates = 0;

    explicit Episode(const Trace& trace) {
        // Predeclare independent identities in the same world coordinates.
        // SDK graph construction and revision costs are outside this test.
        StableGraphCut graph{1, "map", std::string(64, 'a'), {}, {}};
        for (const auto& frame : trace.circles)
            if (frame.registration)
                graph.anchors.emplace(std::to_string(frame.scan.key.sequence), AnchorPose2D{});
        if (!map.apply_graph(0, graph)) throw std::runtime_error("initial graph rejected");
    }

    // SDK substitute: a scheduled registration supplies the exact logical
    // odometry basis at this scan. Unregistered scans keep the last basis.
    void consume(const Circle& frame, const GeometryScan& scan, unsigned hits,
                 std::optional<AnchorPose2D> fit = std::nullopt) {
        if (frame.registration) {
            anchor = std::to_string(scan.key.sequence);
            basis = compose(bridge, frame.drift);
            ++registered;
        }
#if __has_include(<map_write.hpp>)
        std::optional<GeometryScan> write;
        if (const auto delta = map_write_delta(inverse(basis), fit, frame.registration, 1, 1)) {
            write = scan;
            apply_map_write(*write, *delta);
        }
        const auto& input = write ? *write : scan;
#else
        //Compatible The baseline always writes uncorrected logical rays.
        (void)fit;
        const auto& input = scan;
#endif
        const auto result = map.consume(map.revision(), {1, anchor, basis}, input,
                                        &n10plus_geometry_profile, scan.sample_steady_ns, false);
        if (result.status != StableFrameStatus::applied)
            throw std::runtime_error("consume failed: " + std::to_string(int(result.status)));
        map.preview_grid();
        ++commits;
        written_hits += hits;
    }

    TrackingDecision match(const FixedGrid& grid, const GeometryScan& scan) {
        return tracker.observe(grid, cell, inverse(basis), scan.beams.front().origin_odom,
                               scan.beams, scan.key.ros_stamp_ns, scan.key.sequence);
    }

    void process(const Circle& frame, const GeometryScan& scan, TrackingDecision step, unsigned hits) {
        if (step.writable() || !step.anchor) confirmation = {};
        if (step.writable()) {
            consume(frame, scan, hits, step.anchor);
            return;
        }
        ++isolated;
        if (step.anchor && confirmation.add(*step.anchor, scan.beams.front().origin_odom,
                scan.key.ros_stamp_ns, scan.key.sequence, 1, "laser") == 3) {
            bridge = compose(basis, compose(*step.anchor, bridge));
            map.begin_epoch();
            map.preview_grid();
            tracker = {};
            confirmation = {};
            ++updates;
        }
    }
};

void dump_map(const Episode& e) {
    const auto& grid = *e.map.preview_grid();
    const auto width = grid.extent.upper.x-grid.extent.lower.x;
    for (std::size_t i = 0; i < grid.pixels.size(); ++i)
        if (grid.pixels[i] == 4)
            std::cout << "pixel " << grid.origin.x+cell*(i%width+.5) << ' '
                      << grid.origin.y+cell*(i/width+.5) << '\n';
}

#ifdef FIT_DIAGNOSTIC
// Signed wall offsets from truth before matching, occupied rows only.
void dump_corridor(const FixedGrid& grid, const Trace& trace) {
    const auto width = grid.extent.upper.x-grid.extent.lower.x;
    for (auto y = 0; y < grid.extent.upper.y-grid.extent.lower.y; ++y) {
        const auto start = grid.pixels.begin()+y*width;
        const auto count = std::count(start, start+width, 4);
        if (!count) continue;
        const auto centre = grid.origin.y+cell*(y+.5);
        const auto& target = centre < 0 ? trace.targets.front() : trace.targets.back();
        std::cout << "row " << target.segment << ' ' << centre-target.point.y << ' ' << count << '\n';
    }
}

void dump_costs(const TrackingConsistency& tracker) {
    const auto& c = diagnostic::costs;
#ifdef ADAPTIVE_METRICS
    const auto& m = tracker.metrics();
    std::cout << "adaptive " << c.read << ' ' << c.scales << ' ' << c.iterations << ' '
              << m.centres << ' ' << m.reused << ' ' << m.pixels << ' ' << m.scales << ' '
              << m.chosen_radius_sum << ' ' << m.surfaces << ' ' << m.pairs << ' '
              << m.iterations << ' ' << m.rank << '\n';
#else
    (void)tracker;
    std::cout << "legacy " << c.add << ' ' << c.solve << '\n';
#endif
}
#endif

void dump_error(AnchorPose2D pose, Point body, double yaw, Point truth) {
    const auto p = project(pose, body);
    std::cout << ' ' << p.x-truth.x << ' ' << p.y-truth.y << ' ' << yaw+pose.yaw;
}

void run(const std::string& mode, const Trace& trace, double generation) {
    Episode e(trace);
    const auto grid = reference(trace);
    std::cout << "scene " << trace.name << ' ' << generation << '\n';
    for (const auto& t : trace.targets)
        std::cout << "target " << t.segment << ' ' << t.point.x << ' ' << t.point.y << ' '
                  << t.normal.x << ' ' << t.normal.y << '\n';
    for (const auto& frame : trace.circles) {
        auto scan = frame.scan;
        if (mode == "input") {
            std::cout << "scan " << scan.key.sequence << ' ' << scan.key.ros_stamp_ns << ' '
                      << frame.registration << ' ' << frame.drift.yaw << '\n';
            for (const auto& ray : scan.beams) {
                const auto p = ray.endpoint_odom.value_or(Point{});
                std::cout << ray.index << ' ' << int(ray.kind) << ' ' << ray.origin_odom.x << ' '
                          << ray.origin_odom.y << ' ' << p.x << ' ' << p.y << '\n';
            }
            continue;
        }
        unsigned hits = 0;
        for (auto& ray : scan.beams) {
            if (ray.kind == BeamKind::hit) ++hits;
            // Prepare logical input outside timing, as in the moving-offset fixture.
            ray.origin_odom = project(e.bridge, ray.origin_odom);
            if (ray.endpoint_odom) ray.endpoint_odom = project(e.bridge, *ray.endpoint_odom);
        }
        const auto body = scan.beams.front().origin_odom;
        const auto prior = inverse(e.basis);
        const double logical_yaw = e.bridge.yaw+frame.drift.yaw;
        TrackingDecision step{TrackingResult::unknown};
        const auto updates = e.updates;
        const auto registered = e.registered;
#ifdef FIT_DIAGNOSTIC
        diagnostic::costs = {};
        if (mode == "core" && trace.name == "corridor")
            dump_corridor(*e.map.preview_grid(), trace);
#endif
        const auto cpu = std::clock();
        const auto start = Clock::now();
        if (mode == "fixed") {
            e.consume(frame, scan, hits);
        } else {
            step = e.match(mode == "observe" ? grid : *e.map.preview_grid(), scan);
#ifdef FIT_DIAGNOSTIC
            // Read metrics before a successful epoch transition resets the tracker.
            dump_costs(e.tracker);
#endif
            if (mode == "core") e.process(frame, scan, step, hits);
        }
        const auto wall_ms = elapsed(start);
        const double cpu_ms = 1000.*(std::clock()-cpu)/CLOCKS_PER_SEC;
        std::cout << "frame " << scan.beams.size() << ' ' << hits << ' ' << cpu_ms << ' '
                  << wall_ms << ' ' << step.anchor.has_value() << ' ' << step.writable() << ' '
                  << (step.result == TrackingResult::lost) << ' ' << (registered != e.registered)
                  << ' ' << (updates != e.updates) << ' ' << frame.registration;
        dump_error(prior, body, logical_yaw, frame.truth);
        dump_error(step.anchor.value_or(prior), body, logical_yaw, frame.truth);
        // The active transform after this circle includes any formal registration
        // or epoch change. An isolated circle never contributes a map write.
        dump_error(inverse(e.basis), project(e.bridge, frame.scan.beams.front().origin_odom),
                   e.bridge.yaw+frame.drift.yaw, frame.truth);
        std::cout << '\n';
    }
    std::cout << "totals " << e.registered << ' ' << e.isolated << ' ' << e.commits << ' '
              << e.written_hits << ' ' << e.updates << '\n';
    if (mode == "core" || mode == "fixed") dump_map(e);
}
}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    const std::string mode = argv[1];
    if (mode != "observe" && mode != "core" && mode != "fixed" && mode != "input") return 2;
    std::cout << std::setprecision(17);
    for (const auto name : {"wall", "moving", "corridor", "arc", "corner"}) {
        const auto start = Clock::now();
        const auto trace = generate(name);
        run(mode, trace, mode == "input" ? 0 : elapsed(start));
    }
    if (mode == "input") return 0;
    rusage usage{};
    if (getrusage(RUSAGE_SELF, &usage)) throw std::runtime_error("getrusage");
#ifdef __APPLE__
    std::cout << "rss_bytes " << usage.ru_maxrss << '\n';
#else
    std::cout << "rss_bytes " << usage.ru_maxrss*1024LL << '\n';
#endif
}
