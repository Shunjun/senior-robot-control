#include "cell_evidence.hpp"
#include "tracking_consistency.hpp"
#include "n10plus_geometry_profile.hpp"
#include "cell_evidence_fixture.hpp"
#include "map_write.hpp"
#include "adaptive_trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
using namespace minimal_vehicle::native;

using cell_fixture::require;
using cell_fixture::Episode;

std::vector<std::uint8_t> semantic_checkpoint(const CellEvidence& core) {
    auto cp = core.capture_checkpoint();
    cp.cut_revision = 0;
    return encode_checkpoint(cp);
}

struct TrackingRoom {
    Point body{120, -85};
    FixedGrid grid{{{0, 0}, {500, 500}}, {112.485, -92.515}, 1, std::vector<std::uint8_t>(250000, 1)};
    std::vector<GeometryBeam> rays;

    TrackingRoom() {
        for (int i = 0; i < 100; ++i) {
            wall(410, 50 + i);
            wall(350 + i, 440);
        }
    }

    void wall(int x, int y) {
        grid.pixels[y * 500 + x] = 4;
        rays.push_back({rays.size(), BeamKind::hit, body,
                        Point{body.x + (x - 250) * .03, body.y + (y - 250) * .03}});
    }

    AnchorPose2D prediction(double dx, double dy, double angle) const {
        return {{body.x + dx - std::cos(angle) * body.x + std::sin(angle) * body.y,
                 body.y + dy - std::sin(angle) * body.x - std::cos(angle) * body.y}, angle};
    }

    double error(AnchorPose2D pose) const {
        const auto delta = offset(pose);
        return std::hypot(delta.x, delta.y);
    }

    Point offset(AnchorPose2D pose) const {
        const auto exact = prediction(0, 0, pose.yaw);
        return {pose.translation.x - exact.translation.x, pose.translation.y - exact.translation.y};
    }
};

void check_terrain_cut() {
    Episode e;
    e.scan.depth.emplace();
    GeometryBeam beam{0, BeamKind::hit,{.015,.015},Point{2.115,.015}};
    beam.prefix=BeamPrefix{Point{.915,.015},Point{.615,.015},beam.endpoint_odom};
    for (int i=0;i<12;++i)
        require(e.send({beam},&n10plus_geometry_profile)==StableFrameStatus::applied,"prefix scan");
    require(e.core.cell({10,0}).measured && !e.core.cell({45,0}).measured,"hit extended free");
    const auto before=e.core.persistent_revision(), version=e.core.display_grid()->version;
    e.scan.depth->push_back({{.315,.015},3});
    e.send({beam},&n10plus_geometry_profile);
    require(e.core.persistent_revision()>before && e.core.display_grid()->version>version,"depth-only revision");
    auto cp=e.core.capture_checkpoint();
    require(cp.format_version==5 && std::count_if(cp.packed_cells.begin(),cp.packed_cells.end(),
        [](auto c){return c>>4==3;})==1,"edge missing or spread");
    CellRuntimeBinding binding{"map",1,13,std::string(64,'e'),"boot"};
    auto restored=CellEvidence::restore_checkpoint(cp,e.graph,
        e.core.capture_runtime().encode(binding,32<<20),binding,32<<20);
    require(semantic_checkpoint(*restored)==semantic_checkpoint(e.core),"dual restoration");
    e.graph.sequence++;
    e.graph.anchors.at("a").translation.x+=1;
    e.graph.anchor_digest=std::string(64,'f');
    require(restored->apply_graph(restored->revision(),e.graph),"anchor move");
    auto moved=restored->capture_checkpoint();
    require(std::none_of(moved.packed_cells.begin(),moved.packed_cells.end(),
        [](auto c){return c>>4;}),"stale edge");
}

void check_moving_offset() {
    TrackingRoom room;
    TrackingConsistency tracking;
    LocalConfirmation confirmation;
    const auto prior = room.prediction(.06, -.05, .008);
    const auto project = [](AnchorPose2D pose, Point p) {
        const auto c = std::cos(pose.yaw), s = std::sin(pose.yaw);
        return Point{pose.translation.x + c * p.x - s * p.y,
                     pose.translation.y + s * p.x + c * p.y};
    };
    // Keep the graph basis fixed. A confirmed fit changes only the bridge:
    // new logical coordinates = inverse(prior) * fit * old logical coordinates.
    auto fit = prior;
    const auto logical = [&](Point p) {
        const auto mapped = project(fit, p);
        return project({{}, -prior.yaw}, {mapped.x - prior.translation.x,
                                          mapped.y - prior.translation.y});
    };
    unsigned updates = 0;
    for (unsigned i = 1; i <= 7; ++i) {
        room.body.x += .06;
        const auto body = logical(room.body);
        auto rays = room.rays;
        for (auto& ray : rays) {
            ray.origin_odom = body;
            ray.endpoint_odom = logical(*ray.endpoint_odom);
        }
        const auto stamp = i * 100'000'000ULL;
        const auto step = tracking.observe(room.grid, .03, prior, body, rays, stamp, i);
        if (i == 1) {
            const auto pose = step.anchor.value_or(prior);
            std::cout << "moving error_m=" << room.error(pose) << " yaw_rad=" << pose.yaw << '\n';
        }
        if (i <= 3) {
            require(!step.writable(), "cross-cell offset reached the old graph basis");
            require(step.anchor && room.error(*step.anchor) < .015 &&
                    std::abs(step.anchor->yaw) < .002, "moving fit did not reduce pose error");
            if (confirmation.add(*step.anchor, body, stamp, i, 7, "lidar") == 3) {
                fit = *step.anchor;
                ++updates;
            }
        } else {
            require(step.writable() && !step.anchor, "corrected mapping stalled or refit");
            for (const auto& ray : rays) {
                const auto p = project(prior, *ray.endpoint_odom);
                const auto expected = *room.rays[ray.index].endpoint_odom;
                require(std::hypot(p.x - expected.x, p.y - expected.y) < .015,
                        "confirmed wall would be redrawn outside the original cell");
            }
        }
    }
    require(updates == 1, "moving fit must advance the bridge exactly once");

    // The first sample is below the fit floor. The second admits a useful
    // sub-cell fit, but neither should request a new odometry epoch.
    for (unsigned i = 8; i <= 13; ++i) {
        const auto noise = i % 2 ? room.prediction(.018, -.016, 0)
                                 : room.prediction(.008, -.006, .0005);
        const auto step = tracking.observe(room.grid, .03, noise, room.body, room.rays,
                                           i * 100'000'000ULL, i);
        require(step.writable() && step.anchor.has_value() == (i % 2 != 0),
                "sub-cell noise interrupted mapping or discarded the usable fit");
    }
}

void check_stationary_yaw() {
    TrackingRoom room;
    TrackingConsistency tracking;
    LocalConfirmation confirmation;
    unsigned updates = 0;
    const auto small_turn = room.prediction(0, 0, .012);
    const auto turn = tracking.observe(room.grid, .03, small_turn, room.body, room.rays, 1, 1);
    require(!turn.writable() && turn.anchor, "distant wall crossed cells below the loss threshold");
    const std::vector<GeometryBeam> clear{{0, BeamKind::clear, {}, Point{5, 0}}};
    require(!tracking.observe(room.grid, .03, small_turn, room.body, clear, 2, 2).writable(),
            "unconfirmed yaw allowed a double-zero clear");
    tracking = {};
    auto prior = room.prediction(0, 0, .05);
    for (unsigned i = 1; i <= 5; ++i) {
        auto step = tracking.observe(room.grid, .03, prior, room.body, room.rays, i * 100000000, i);
        if (i <= 3) {
            require(!step.writable() && step.anchor && std::abs(step.anchor->yaw) < .003 &&
                    room.error(*step.anchor)<.02, "remote wall yaw lost or admitted before correction");
            if (confirmation.add(*step.anchor,room.body,i*100000000,i,7,"lidar")==3) {
                prior = *step.anchor;
                ++updates;
            }
        } else {
            require(step.writable() && !step.anchor, "confirmed correction stalled mapping");
        }
    }
    require(updates==1, "local confirmation did not commit exactly once");
    confirmation = {};
    auto pose = room.prediction(.02, .01, .01);
    require(confirmation.add(pose,room.body,1,1,7,"lidar")==1 &&
            confirmation.add(pose,room.body,2,1,7,"lidar")==1 &&
            confirmation.add(pose,room.body,3,2,8,"lidar")==1 &&
            confirmation.add(pose,room.body,4,3,8,"new")==1 &&
            confirmation.add(room.prediction(.1,.08,.01),room.body,5,4,8,"new")==1,
            "confirmation mixed duplicate, obsolete or inconsistent evidence");
    auto aligned = tracking.observe(room.grid, .03, {{0, 0}, 0}, room.body, room.rays, 600000000, 6);
    require(aligned.writable() && !aligned.anchor, "mapping did not resume after alignment");
}

void check_single_wall() {
    TrackingRoom room;
    room.rays.erase(std::remove_if(room.rays.begin(), room.rays.end(),
        [&](const auto& ray){return ray.endpoint_odom->y > room.body.y;}), room.rays.end());
    TrackingConsistency tracking;
    const auto prior = room.prediction(.07, .03, 0);
    const auto step = tracking.observe(room.grid, .03, prior, room.body, room.rays, 1, 1);
    const auto delta = room.offset(step.anchor.value_or(prior));
    std::cout << "single normal_m=" << delta.x << " tangent_m=" << delta.y << '\n';
    require(step.anchor && std::abs(delta.x) < .015 && std::abs(delta.y - .03) < 1e-9 &&
            !step.writable(), "single wall lost normal correction or changed tangent");
}

void check_parallel_tie() {
    TrackingConsistency tracking;
    TrackingRoom ambiguous;
    for (int i = 0; i < 100; ++i)
        ambiguous.grid.pixels[(50 + i) * 500 + 416] = 4;
    const auto prior = ambiguous.prediction(.09, .04, 0);
    const auto tie = tracking.observe(ambiguous.grid, .03, prior, ambiguous.body, ambiguous.rays, 2, 2);
    const auto delta = ambiguous.offset(tie.anchor.value_or(prior));
    std::cout << "tie ambiguous_m=" << delta.x << " independent_m=" << delta.y << '\n';
    require(tie.anchor && std::abs(delta.x - .09) < 1e-9 && std::abs(delta.y) < .015,
            "parallel tie changed the ambiguous axis or suppressed the independent wall");
}

void check_occluded_corridor() {
    TrackingRoom room;
    room.rays.clear();
    std::fill(room.grid.pixels.begin(), room.grid.pixels.end(), 1);
    for (int y = 140; y <= 360; ++y) {
        room.wall(200, y);
        room.wall(300, y);
        if (y >= 220 && y < 270) {
            // An object in front of the right wall is a real hit, not a wall constraint.
            room.rays.back().endpoint_odom->x -= .24;
        }
    }
    TrackingConsistency tracking;
    room.body.y += .24;
    for (auto& ray : room.rays) ray.origin_odom = room.body;
    const auto prior = room.prediction(.065, .13, .014);
    const auto step = tracking.observe(room.grid, .03, prior, room.body, room.rays, 1, 1);
    const auto pose = step.anchor.value_or(prior);
    const auto delta = room.offset(pose);
    std::cout << "corridor lateral_m=" << delta.x << " along_m=" << delta.y << " yaw_rad=" << pose.yaw << '\n';
    require(step.anchor && std::abs(delta.x) < .015 && std::abs(delta.y - .13) < 1e-9 &&
            std::abs(pose.yaw) < .002, "occlusion biased corridor pose or changed longitudinal prediction");
}

void check_tracking_consistency() {
    TrackingRoom room;
    TrackingConsistency tracking;
    const auto bad = room.prediction(-1, -1, 0);
    const std::vector<GeometryBeam> hidden(30, {0, BeamKind::invalid, {}, std::nullopt});
    const std::vector<GeometryBeam> clear{{0, BeamKind::clear, {}, Point{5, 0}}};
    const auto observe = [&](unsigned tick, const auto& rays) {
        return tracking.observe(room.grid, .03, bad, room.body, rays, tick * 10000000ULL, tick);
    };
    require(!observe(1,room.rays).writable(), "conflict admitted");
    for (unsigned i = 2; i <= 11; ++i)
        require(observe(i,hidden).result == TrackingResult::unknown, "occlusion confirmed pose");
    require(!observe(12,clear).writable(), "suspect clear could erase wall");
    require(observe(15,room.rays).result == TrackingResult::conflict, "early loss");
    require(observe(30,room.rays).result == TrackingResult::lost, "short occlusion reset streak");

    tracking = {};
    observe(40, room.rays);
    observe(55, room.rays);
    require(observe(200,room.rays).result == TrackingResult::conflict, "joined across gap");
    require(tracking.observe(room.grid, .03, {{0, 0}, 0}, room.body, room.rays, 2100000000ULL, 210).writable(),
            "stable wall did not recover");
    require(observe(220,clear).writable(), "healthy double-zero blocked");
    std::fill(room.grid.pixels.begin(), room.grid.pixels.end(), 2);
    require(observe(230,room.rays).writable(), "inferred free caused loss");
}

void check_sustained_conflicts() {
    TrackingRoom room;
    TrackingConsistency tracking;
    const auto bad = room.prediction(-1, -1, 0);
    auto conflict = [&](unsigned tick, unsigned circle) {
        return tracking.observe(room.grid, .03, bad, room.body, room.rays, tick * 100000000ULL, circle);
    };
    require(!conflict(1,1).writable(), "conflict written");
    require(!conflict(2,1).writable(), "duplicate written");
    require(conflict(3,2).result==TrackingResult::conflict, "duplicate voted twice");
    require(conflict(4,3).result==TrackingResult::lost, "persistent contradictions ignored");
    room.rays.clear();
    for (int i = -50; i <= 50; ++i)
        room.rays.push_back({room.rays.size(), BeamKind::hit, room.body,
                             Point{room.body.x + 2, room.body.y + i * .05}});
    tracking = {};
    for (unsigned i = 1; i <= 6; ++i)
        require(conflict(i,i).result!=TrackingResult::lost, "single direction triggered search");
}

void check_new_epoch_after_movement() {
    Episode e;
    for (int i=0; i<6; ++i) e.wall({0,0});
    const auto before=semantic_checkpoint(e.core);
    const auto cp=e.core.capture_checkpoint();
    auto prior=CellEvidence::restore_checkpoint(cp,cp.graph,
        e.core.capture_runtime().encode({"map",7,6,std::string(64,'b'),"old"},8*1024*1024),
        {"map",7,6,std::string(64,'b'),"old"},8*1024*1024);
    Episode moved;
    moved.wall({2,1});
    auto consume=[&](CellEvidence& owner) {
        return owner.consume(owner.revision(),{1,"a",e.pose},moved.scan,
            &n10plus_geometry_profile,moved.scan.sample_steady_ns).status;
    };
    require(consume(*prior)==StableFrameStatus::duplicate,"ordinary rewind passed");
    for(auto* owner:{&e.core,prior.get()}) {
        owner->begin_epoch();
        require(semantic_checkpoint(*owner)==before,"reanchor changed the stable map");
        require(consume(*owner)==StableFrameStatus::applied,"real new clock was rejected");
    }
    require(semantic_checkpoint(e.core)==semantic_checkpoint(*prior),"reanchor replay diverged");
    const auto next=e.core.capture_checkpoint();
    const CellRuntimeBinding binding{"map",7,7,std::string(64,'a'),"new"};
    auto restarted=CellEvidence::restore_checkpoint(next,next.graph,
        e.core.capture_runtime().encode(binding,8*1024*1024),binding,8*1024*1024);
    moved.wall({2,1});
    require(consume(*restarted)==StableFrameStatus::applied,"second restart failed");
}

void check_runtime_cut_preserves_partial_view() {
    for (unsigned cut : {1u, 2u, 4u}) {
        Episode e;
        for (unsigned i=0;i<cut;++i) e.wall({0,0});
        const auto cp=e.core.capture_checkpoint();
        const CellRuntimeBinding binding{"map",7,cut,std::string(64,'b'),"boot"};
        const auto frozen=e.core.capture_runtime();
        const auto bytes=frozen.encode(binding,8*1024*1024);
        auto restored=CellEvidence::restore_checkpoint(cp,cp.graph,bytes,binding,8*1024*1024);
        auto empty=CellEvidence::restore_checkpoint(cp,cp.graph);
        for(unsigned i=cut;i<cut+5;++i) {
            e.wall({0,0});
            const auto feed=[&](CellEvidence& target) {
                return target.consume(target.revision(),{1,"a",e.pose},e.scan,&n10plus_geometry_profile,e.scan.sample_steady_ns).status;
            };
            require(feed(*restored)==StableFrameStatus::applied,"runtime resumed frame rejected");
            require(feed(*empty)==StableFrameStatus::applied,"empty-runtime control rejected");
            require(semantic_checkpoint(e.core)==semantic_checkpoint(*restored),"runtime changed anchored durable structure");
            require(e.core.display_grid()->pixels==restored->display_grid()->pixels,"runtime changed candidate preview");
            if(i==2 && cut==2) require(!empty->cell({133,45}).stable && restored->cell({133,45}).stable,
                                        "missing-view control failed to expose source21 hole");
        }
        require(bytes==frozen.encode(binding,8*1024*1024),"freeze changed with live updates");
        bool refused=false;try{frozen.encode(binding,32);}catch(const std::length_error&){refused=true;}
        require(refused,"budget truncated runtime");
        for(unsigned mismatch=0;mismatch<5;++mismatch) {
            auto wrong=binding;
            if(mismatch==0) ++wrong.watermark;
            if(mismatch==1) ++wrong.content_generation;
            if(mismatch==2) wrong.map_id="other-map";
            if(mismatch==3) wrong.fixed_sha256=std::string(64,'c');
            if(mismatch==4) wrong.evidence_epoch="other-boot";
            refused=false;try{CellEvidence::restore_checkpoint(cp,cp.graph,bytes,wrong,8*1024*1024);}catch(const std::invalid_argument&){refused=true;}
            require(refused,"runtime accepted mismatched binding");
        }
        auto wrong_cp=cp;++wrong_cp.support_high_water;
        refused=false;try{CellEvidence::restore_checkpoint(wrong_cp,cp.graph,bytes,binding,8*1024*1024);}catch(const std::invalid_argument&){refused=true;}
        require(refused,"runtime accepted different anchored structure");
        auto corrupt=bytes;corrupt.back()^=1;
        refused=false;try{CellEvidence::restore_checkpoint(cp,cp.graph,corrupt,binding,8*1024*1024);}catch(const std::invalid_argument&){refused=true;}
        require(refused,"runtime accepted corrupt bytes");
    }
}

void check_single_origin_rotation_noise_and_second_view() {
    Episode e;
    for(unsigned i=0;i<24;++i) {
        e.wall({0,0},4.02+(i%2?.008:-.008),i%2?200:0);
        require(e.core.cell({133,45}).stable==(i>=2), "static wall needs three independent hits");
    }
    for(unsigned i=0;i<12;++i)e.wall({.01,.005});
    require(e.core.cell({133,45}).stable,"pose noise removed static confirmation");
    for(unsigned i=0;i<6;++i)e.wall({0,2});
    require(e.core.cell({133,45}).stable,"second view weakened static confirmation");
    require(e.core.surface_quality({133,45}).second_view_hits>=3,"second view did not strengthen surface evidence");
    require(!e.core.cell({134,45}).stable,"adjacent jitter cell borrowed confirmation");
}

void check_candidate_visibility_and_finite_ray() {
    Episode e;
    for (unsigned i = 0; i < 3; ++i) e.wall({0, 0});
    const Cell wall{133, 45};
    const Cell neighbour{133, 43};
    require(e.core.cell(wall).stable && e.core.cell(neighbour).stable, "missing wall baseline");
    // Trim the far end of a uniquely associated wall. Its current contour
    // cannot certify a new segment; its previously seen middle stays visible.
    auto trimmed = e.scan.beams;
    trimmed.resize(57);
    require(e.send(trimmed, &n10plus_geometry_profile) == StableFrameStatus::applied, "trim rejected");
    require(e.core.cell(wall).stable, "unqualified contour dropped the observed wall");
    const Point origin{0, 1.365};
    const auto pulse = [&](BeamKind kind, Point end) {
        require(e.send({{0, kind, origin, end}}, &n10plus_geometry_profile) == StableFrameStatus::applied,
                "visibility probe rejected");
    };
    pulse(BeamKind::hit, {2, 1.365});
    require(e.core.cell(wall).stable, "near occluder erased the wall");
    pulse(BeamKind::clear, {5, 1.365});
    require(e.core.cell(wall).stable, "no-return erased the wall");
    pulse(BeamKind::hit, {5, 1.365});
    require(e.core.cell(wall).stable && e.core.cell(neighbour).stable,
            "one crossing must preserve stable wall and neighbour");
    for (unsigned i = 0; i < GeometryLimits{}.max_frames; ++i)
        pulse(BeamKind::clear, {5, 1.365});
    require(e.core.cell(neighbour).stable, "missing track removed durable wall");
    for (unsigned i = 0; i < 16; ++i) e.wall({0, 0});
    require(e.core.cell(wall).stable, "single-origin recovery failed");
}

void check_adjacent_independent_surface_and_new_extension() {
    // Break caught: a whole contour's view must not confirm a newly visible cell.
    Episode e;
    for (unsigned i = 0; i < 18; ++i) e.wall({0, 0});
    for (unsigned i = 0; i < 6; ++i) {
        std::vector<GeometryBeam> beams;
        for (unsigned j = 0; j < 68; ++j)
            beams.push_back({j, BeamKind::hit, {0, 2}, Point{4.005, .015 + .045 * j}});
        // A separate adjacent parallel object, separated in scan index and y.
        beams.push_back({100, BeamKind::invalid, {0, 2}, std::nullopt});
        for (unsigned j = 0; j < 12; ++j)
            beams.push_back({101 + j, BeamKind::hit, {0, 2}, Point{4.065, 3.405 + .045 * j}});
        require(e.send(std::move(beams), &n10plus_geometry_profile) == StableFrameStatus::applied,
                "adjacent surface frame rejected");
        if(i<2) require(!e.core.cell({135,119}).stable,"new independent object borrowed old wall votes");
    }
    require(e.core.cell({133, 45}).stable, "second view did not confirm the original wall beside a new object");
    require(e.core.cell({135, 119}).stable,
            "independent adjacent object did not confirm from its own repeated hits");

    Episode parallel;
    for (unsigned i = 0; i < 16; ++i) parallel.wall({0, 0});
    for (unsigned i = 0; i < 10; ++i) {
        std::vector<GeometryBeam> beams;
        for (unsigned j = 0; j < 68; ++j)
            beams.push_back({j, BeamKind::hit, {0, 2}, Point{4.005, .015 + .045 * j}});
        beams.push_back({68, BeamKind::invalid, {0, 2}, std::nullopt});
        for (unsigned j = 0; j < 12; ++j)
            beams.push_back({69 + j, BeamKind::hit, {0, 2}, Point{4.035, 3.04 + .045 * j}});
        require(parallel.send(std::move(beams), &n10plus_geometry_profile) == StableFrameStatus::applied,
                "parallel contour scan rejected");
        if(i<2) require(!parallel.core.cell({134,101}).stable,"parallel object borrowed old track votes");
    }
    require(parallel.core.cell({133, 45}).stable && parallel.core.cell({134, 101}).stable, "independent parallel track did not confirm from its own repeated hits");
}

std::vector<GeometryBeam> sampled_room(double x, std::optional<double> target = std::nullopt) {
    const double pi = std::acos(-1.0);
    const float first = -pi, step = 2 * pi / 360;
    const Point origin{x + .15, 0};
    std::vector<GeometryBeam> beams;
    for (unsigned i = 0; i < 360; ++i) {
        // Match the LaserScan float32 wire values used by the real SDK fixture.
        const double generated = -pi + i * (2 * pi / 360);
        const double dx = std::cos(generated), dy = std::sin(generated);
        const double h = dx ? ((dx > 0 ? 5 : -3) - origin.x) / dx
                            : std::numeric_limits<double>::infinity();
        const double v = dy ? (dy > 0 ? 4 : -2) / dy : std::numeric_limits<double>::infinity();
        double measured = std::min(h, v);
        if (target && dx > 0) {
            const double foreground = (*target - origin.x) / dx;
            if (foreground > 0 && std::abs(foreground * dy) <= .3)
                measured = std::min(measured, foreground);
        }
        const float range = measured;
        const double angle = first + i * static_cast<double>(step);
        beams.push_back({i, BeamKind::hit, origin,
            Point{origin.x + range * std::cos(angle), range * std::sin(angle)}});
    }
    return beams;
}

void check_local_segment_second_view() {
    Episode e;
    // A near end alternates between two crop lengths, defeating the full
    // contour fit while leaving the same middle samples identifiable.
    for (unsigned i = 0; i < 26; ++i) {
        const Point origin{0, i < 16 ? 0. : .8};
        std::vector<GeometryBeam> beams;
        for (unsigned j = i % 2 ? 9 : 0; j < 68; ++j)
            beams.push_back({j, BeamKind::hit, origin,
                Point{i % 2 ? 4.012 : 4.028, .015 + .045 * j}});
        require(e.send(std::move(beams), &n10plus_geometry_profile) == StableFrameStatus::applied,
                "alternating contour frame rejected");
        if (i >= 6 && i < 16) {
            require(e.core.cell({134,45}).stable,
                    "cropped stationary wall did not retain local C");
        }
        if (i < 2) require(!e.core.cell({134,45}).stable, "local segment upgraded early");
    }
    require(e.core.cell({134,45}).stable && !e.core.cell({133,45}).stable,
            "cropped jittering wall lost real second view or duplicated its vote");
}

void check_room_view_transition_retains_only_live_track_evidence() {
    Episode e;
    for (unsigned i = 0; i < 15; ++i)
        require(e.send(sampled_room(0), &n10plus_geometry_profile) == StableFrameStatus::applied,
                "stationary room frame failed");
    const auto first = e.core.display_grid()->pixels;
    require(std::find(first.begin(), first.end(), 4) != first.end(), "stationary sampled room lost stable cells");
    require(std::find(first.begin(), first.end(), 4) != first.end(), "stationary sampled room did not confirm");
    for (unsigned i = 0; i < 14; ++i)
        require(e.send(sampled_room(.8), &n10plus_geometry_profile) == StableFrameStatus::applied,
                "second sampled room frame failed");
    const auto confirmed = e.core.persistent_pixels();
    require(std::find(confirmed.begin(), confirmed.end(), 4) != confirmed.end(),
            "same live room track lost its first view during temporary requalification");
}

void check_stationary_room_range_jitter() {
    Episode e;
    for (unsigned frame = 0; frame < 32; ++frame) {
        auto beams = sampled_room(0, frame % 25 < 18 ? std::nullopt
            : std::optional<double>(2 + (frame % 7) * .12));
        for (auto& beam : beams) {
            auto& p = *beam.endpoint_odom;
            const auto o = beam.origin_odom;
            const double range = std::hypot(p.x - o.x, p.y - o.y);
            const double noise = .013 * std::sin(beam.index * 1.37 + frame * 1.73);
            p = {p.x + noise * (p.x - o.x) / range, p.y + noise * (p.y - o.y) / range};
        }
        require(e.send(std::move(beams), &n10plus_geometry_profile) == StableFrameStatus::applied,
                "noisy room frame rejected");
        if (frame < 6) continue;
        unsigned covered = 0;
        // A continuous metre of the measured left wall, away from corners.
        for (int y = -35; y < 0; ++y) {
            covered += e.core.cell({-100,y}).stable || e.core.cell({-101,y}).stable;
        }
        require(covered >= 8, "stationary noisy wall failed local repeated-hit qualification");
        const auto& pixels = e.core.display_grid()->pixels;
        require(std::find(pixels.begin(), pixels.end(), 4) != pixels.end(), "stationary noisy room did not confirm reliable samples");
    }
}

void check_unbound_motion_retires_candidate_identity() {
    Episode e;
    GeometryTracker tracker;
    for (unsigned i = 0; i < 18; ++i) {
        e.wall({0, 0});
        tracker.update(e.scan, &n10plus_geometry_profile, e.scan.sample_steady_ns, false);
    }
    const auto original = tracker.active_track_ids();
    require(original.size() == 1, "motion control needs one unbound wall track");
    for (unsigned i = 1; i <= 9; ++i) {
        e.wall({0, 0}, 4.005 + .12 * i);
        tracker.update(e.scan, &n10plus_geometry_profile, e.scan.sample_steady_ns, false);
    }
    const auto active = tracker.active_track_ids();
    require(active.size() == 1 && active.front() != original.front(),
            "confirmed motion retained a candidate identity and its old view evidence");
}

void check_full_room_unoccluded_wall_stays_candidate() {
    Episode e;
    require(e.send(sampled_room(0), &n10plus_geometry_profile) == StableFrameStatus::applied,
            "full room initialization failed");
    for (unsigned i = 0; i < 14; ++i)
        require(e.send(sampled_room(0, 2.0 + .12 * i), &n10plus_geometry_profile)
                    == StableFrameStatus::applied, "full room moving scan failed");
    const double pi = std::acos(-1.0);
    for (double angle : {10., 17., 23., 28.}) {
        const double y = 4.85 * std::tan(angle * pi / 180);
        bool candidate = false;
        for (double x : {4.95, 5.0, 5.05})
            for (double offset : {-.025, 0., .025})
                candidate |= e.core.cell({static_cast<std::int64_t>(std::floor(x / .03)),
                    static_cast<std::int64_t>(std::floor((y + offset) / .03))}).stable;
        require(candidate, "unoccluded full-room wall lost stable evidence beside a moving foreground");
    }
}

void check_cell_inference_revocation_and_measured_retention() {
    Episode e;
    const auto clear = GeometryBeam{0, BeamKind::clear, {.015, .015}, Point{5.015, .015}};
    for (unsigned i = 0; i < 2; ++i) require(e.send({clear, clear}) == StableFrameStatus::applied, "clear failed");
    require(!e.core.cell({120, 0}).inferred, "same-frame beams supplied extra Inf votes");
    require(e.send({clear}) == StableFrameStatus::applied, "third clear failed");
    require(e.core.cell({120, 0}).inferred && !e.core.cell({168, 0}).inferred, "three Inf frames did not stop at 5m");
    // Real free crosses the future tail from a different sensor origin.
    for (unsigned i = 0; i < 3; ++i)
        require(e.send({{0, BeamKind::hit, {3.615, -.285}, Point{3.615, .315}}}, nullptr, 500'000'000)
                    == StableFrameStatus::applied, "measured crossing failed");
    require(e.core.cell({120, 0}).measured, "real measured free did not qualify");
    require(e.send({{0, BeamKind::hit, {.015, .015}, Point{2.015, .015}}}) == StableFrameStatus::applied,
            "2m hit failed");
    require(e.core.cell({30, 0}).inferred, "hit erased inferred front");
    require(!e.core.cell({80, 0}).inferred && !e.core.cell({67, 0}).inferred, "2m hit left inferred endpoint/tail");
    require(e.core.cell({120, 0}).measured && !e.core.cell({120, 0}).inferred, "tail erasure lost measured free");
    require(e.core.cell({120, 0}).classification() == CellClass::measured_free
                && e.core.cell({80, 0}).classification() == CellClass::unknown
                && e.core.cell({30, 0}).classification() == CellClass::inferred_free,
            "free classifications lost their distinct evidence semantics");
    for (unsigned i = 0; i < 2; ++i) require(e.send({clear}) == StableFrameStatus::applied, "new clear failed");
    require(!e.core.cell({80, 0}).inferred, "tail revived using pre-revocation Inf votes");
    require(e.send({clear}) == StableFrameStatus::applied && e.core.cell({80, 0}).inferred,
            "three fresh Inf frames did not requalify tail");
    for (const auto& tile : e.core.free_tiles()) require(tile.source.empty(), "new core retained historical ray sources");
}

void check_correction_and_atomic_failure() {
    Episode e;
    for (unsigned i = 0; i < 2; ++i) e.wall({0, 0});
    require(e.core.cell({133, 45}).candidate, "correction fixture needs a candidate");
    e.graph.anchors["b"] = {{0, 0}, 0};
    ++e.graph.sequence;
    require(e.core.apply_graph(e.core.revision(), e.graph), "overlapping anchor rejected");
    require(!e.core.cell({133, 45}).stable, "anchor overlap created evidence without a scan");
    e.graph.anchors["a"] = {{.3, 0}, 0};
    ++e.graph.sequence;
    require(e.core.apply_graph(e.core.revision(), e.graph), "anchor correction failed");
    require(!e.core.cell({133, 45}).candidate && !e.core.cell({143, 45}).stable,
            "graph correction retained runtime votes or invented stable evidence");
    const auto revision = e.core.revision();
    const auto persistent = e.core.persistent_revision();
    require(e.send({{0, BeamKind::clear, {0, 0}, Point{1e6, 0}}}) == StableFrameStatus::capacity,
            "invalid oversized frame accepted");
    require(e.core.revision() == revision && e.core.persistent_revision() == persistent,
            "failed batch leaked a revision");
}

void check_inference_cross_anchor_and_direction() {
    Episode e;
    for (unsigned i = 0; i < 3; ++i)
        require(e.send({{0, BeamKind::clear, {.015, .015}, Point{5.015, .015}}}) == StableFrameStatus::applied,
                "cross-anchor clear failed");
    e.graph.anchors["b"] = {{0, 0}, 0};
    ++e.graph.sequence;
    require(e.core.apply_graph(e.core.revision(), e.graph), "second anchor failed");
    ++e.scan.key.sequence;
    e.scan.key.ros_stamp_ns += 100'000'000;
    e.scan.sample_steady_ns = e.scan.received_steady_ns = e.scan.key.ros_stamp_ns;
    e.scan.beams = {{0, BeamKind::hit, {.015, .015}, Point{2.015, .015}}};
    require(e.core.consume(e.core.revision(), {e.graph.sequence, "b", e.pose}, e.scan, nullptr,
                           e.scan.sample_steady_ns).status == StableFrameStatus::applied,
            "second anchor hit failed");
    require(!e.core.cell({120, 0}).inferred, "other-anchor inference survived a clearing hit");
    Episode crossed;
    crossed.send({{0, BeamKind::clear, {.015, .015}, Point{5.015, .015}}});
    crossed.send({{0, BeamKind::clear, {2.415, -2.985}, Point{2.415, 2.015}}});
    crossed.send({{0, BeamKind::clear, {.015, .015}, Point{5.015, .015}}});
    require(!crossed.core.cell({80, 0}).inferred, "crossing directions supplied a continuous same-direction run");
}

void check_instance_scale_and_persistent_reprojection() {
    // Break caught: hardcoded 5cm traversal/quantization in a 3cm instance.
    CellEvidence fine({0, 0}, {{0, 0}, {200, 4}}, .03);
    CellEvidence coarse({0, 0}, {{0, 0}, {120, 4}}, .05);
    const AnchorPose2D pose{{0, 0}, 0};
    const StableGraphCut graph{1, "map", "digest", {{"a", pose}}, {}};
    for (auto* core : {&fine, &coarse}) {
        require(core->apply_graph(0, graph), "scale graph rejected");
        for (unsigned i = 0; i < 3; ++i) {
            const auto stamp = (i + 1) * 100'000'000ULL;
            GeometryScan scan{{{"boot", "laser", 1, 1}, i + 1, stamp, "map", {}, {}}, stamp, stamp, 0,
                "boot", "laser", {{0, BeamKind::clear, {.015, .015}, Point{5.015, .015}}}};
            require(core->consume(core->revision(), {1, "a", pose}, scan, nullptr, stamp).status
                    == StableFrameStatus::applied, "instance clear failed");
        }
    }
    require(fine.cell({150, 0}).inferred && !coarse.cell({150, 0}).inferred,
            "two resolutions shared cell quantization");
    Episode e;
    for (unsigned i = 0; i < 18; ++i) e.wall({0, 0});
    for (unsigned i = 0; i < 6; ++i) e.wall({0, 2});
    require(e.core.cell({133, 45}).stable, "stable reprojection fixture never confirmed");
    const auto before_correction = e.core.persistent_revision();
    e.graph.anchors["a"] = {{.3, 0}, 0};
    ++e.graph.sequence;
    require(e.core.apply_graph(e.core.revision(), e.graph), "stable anchor translation failed");
    require(!e.core.cell({133, 45}).stable && e.core.cell({143, 45}).stable,
            "stable evidence did not follow its existing anchor");
    require(e.core.persistent_revision() > before_correction, "anchor correction failed to mark persistent content");
    const auto persistent = e.core.persistent_revision();
    // Adding an identical graph cut is not a new observation or persistent edit.
    ++e.graph.sequence;
    require(e.core.apply_graph(e.core.revision(), e.graph), "unchanged graph rejected");
    require(e.core.persistent_revision() == persistent, "unchanged graph triggered content save");
}

void check_pause_without_scans_preserves_wall_and_view_observations() {
    Episode e;
    e.wall({0,0});e.wall({0,0},4.005,0,2'000'000'000);
    require(!e.core.cell({133,45}).stable,"elapsed time supplied a third vote");
    e.wall({0,0});
    require(e.core.cell({133,45}).stable,"pause without scans erased genuine votes");
    for(unsigned i=0;i<3;++i)e.wall({0,2});
    require(e.core.cell({133,45}).stable,"changed view weakened surface");
}
void check_measured_bit_survives_stable_overlap() {
    FixedRaster raster(.03, {0, 0}, {{0, 0}, {4, 4}}, FixedRaster::Mode::cells);
    RasterBatch batch;
    batch.anchor_poses["a"] = {{0, 0}, 0};
    FreeMask bit{};
    bit[0] = 1;
    batch.free_tiles = {{"a", {0, 0}, bit, FreeLayer::measured}, {"a", {0, 0}, bit, FreeLayer::inferred}};
    require(raster.commit(batch), "overlap free seed failed");
    batch = {};
    batch.expected_revision = raster.current().revision;
    batch.supports = {{"s", AnchoredSupport{"a", {.03, {{0, 0}}, {{.015, .015}}}}}};
    require(raster.commit(batch), "overlap stable seed failed");
    auto evidence = raster.cell_evidence({0, 0});
    require(evidence.measured && !evidence.inferred && evidence.stable,
            "stable overlap destroyed the measured bit or retained inferred evidence");
    batch = {};
    batch.expected_revision = raster.current().revision;
    batch.supports = {{"s", std::nullopt}};
    require(raster.commit(batch), "overlap stable removal failed");
    require(raster.cell_evidence({0, 0}).measured && raster.current().grid->pixels[0] == 0,
            "removing stable evidence failed to reveal retained measured free");
}

void check_wall_edge_free() {
    Episode current, previous;
    previous.scan.map_write_version = 2;
    const Point origin{.015, 1.365};
    for (int i = 0; i < 11; ++i) {
        current.wall(origin);
        previous.wall(origin);
    }
    for (int x : {131, 132}) {
        require(previous.core.cell({x, 45}).classification() == CellClass::unknown,
                "v2 replay changed the wall approach");
        require(current.core.cell({x, 45}).classification() == CellClass::measured_free,
                "measured wall approach stayed unknown");
    }
    for (const auto* core : {&current.core, &previous.core}) {
        const auto wall = core->cell({133, 45});
        require(wall.stable && !wall.measured && !wall.inferred &&
                core->surface_quality({133, 45}).confidence == 5, "wall endpoint or score changed");
        require(core->cell({134, 45}).classification() == CellClass::unknown, "wall shadow credited free");
    }

    const auto cp = previous.core.capture_checkpoint();
    const CellRuntimeBinding binding{"map", 1, previous.scan.key.sequence, std::string(64, 'a'), "boot", true};
    const auto runtime = previous.core.capture_runtime().encode(binding, 16*1024*1024);
    auto resumed = CellEvidence::restore_checkpoint(cp, cp.graph, runtime, binding, 16*1024*1024);
    previous.scan.map_write_version = current_map_write_version;
    for (int i = 0; i < 11; ++i) {
        previous.wall(origin);
        require(resumed->consume(resumed->revision(), {1, "a", previous.pose}, previous.scan,
                                 &n10plus_geometry_profile, previous.scan.sample_steady_ns).status
                    == StableFrameStatus::applied, "new observation after v2 restore rejected");
    }
    require(resumed->cell({132, 45}).measured && resumed->cell({133, 45}).stable &&
            semantic_checkpoint(*resumed) == semantic_checkpoint(previous.core),
            "new wall approach diverged after v2 restore");
}

void check_protected_observations() {
    const Point origin{.015, 1.365};
    // A nearby hit must break inference but leave actual traversal votes intact.
    Episode gap;
    const GeometryBeam through{0, BeamKind::hit, origin, Point{4.005, 1.365}};
    const GeometryBeam clear{0, BeamKind::clear, origin, Point{3.975, 1.365}};
    const GeometryBeam nearby{1, BeamKind::hit, {.015, 1.395}, Point{4.005, 1.395}};
    for (int i = 0; i < 2; ++i)
        require(gap.send({through}, &n10plus_geometry_profile) == StableFrameStatus::applied,
                "wall approach rejected");
    for (int i = 0; i < 8; ++i)
        require(gap.send({clear, nearby}, &n10plus_geometry_profile) == StableFrameStatus::applied,
                "protected clear rejected");
    require(gap.core.cell({132, 45}).classification() == CellClass::unknown,
            "nearby hit allowed inference or invented a traversal");
    require(gap.send({clear}, &n10plus_geometry_profile) == StableFrameStatus::applied &&
            !gap.core.cell({132, 45}).inferred, "protected clears advanced the inference run");
    require(gap.send({through}, &n10plus_geometry_profile) == StableFrameStatus::applied &&
            gap.core.cell({132, 45}).measured, "nearby hit reset or penalized measured votes");

    Episode conflict;
    for (int i = 0; i < 11; ++i) {
        std::vector<GeometryBeam> beams{
            through, {1, BeamKind::hit, origin, Point{3.975, 1.368}}};
        if (i % 2) std::swap(beams[0].endpoint_odom, beams[1].endpoint_odom);
        require(conflict.send(beams, &n10plus_geometry_profile) == StableFrameStatus::applied,
                "conflicting rays rejected");
    }
    require(!conflict.core.cell({132, 45}).measured, "adjacent ray overrode an actual hit");
}

void check_half_points_after_miss() {
    Episode e;
    const Cell site{133,45};
    const auto check = [&](double expected, bool stable) {
        require(e.core.surface_quality(site).confidence == expected && e.core.cell(site).stable == stable,
                "miss, half point or local support threshold lost");
    };
    e.wall({0,0},4.012);
    check(1,false);
    e.wall({0,0},4.028);
    check(2,false);
    require(e.send({},&n10plus_geometry_profile)==StableFrameStatus::applied,"miss rejected");
    check(1.5,false);
    e.wall({0,0},4.028);
    check(2.5,false);
    e.wall({0,0},4.012);
    check(3.5,true);
    for (int i=1; i<=3; ++i) {
        require(e.send({{0,BeamKind::hit,{0,1.365},Point{5,1.365}}}, &n10plus_geometry_profile)
                == StableFrameStatus::applied, "half-point crossing rejected");
        check(3.5-i, i<3);
    }
}

void check_candidate_crossing() {
    Episode e;
    e.wall({0,0});
    e.wall({0,0});
    const Cell site{133,45};
    require(e.send({{0,BeamKind::hit,{0,1.365},Point{5,1.365}},
                    {1,BeamKind::hit,{0,1.365},Point{5,1.365}}},&n10plus_geometry_profile)
            == StableFrameStatus::applied,"candidate crossing failed");
    auto repeat = e.scan;
    ++repeat.key.ros_stamp_ns;
    ++repeat.sample_steady_ns;
    ++repeat.received_steady_ns;
    require(e.core.consume(e.core.revision(),{1,"a",e.pose},repeat,&n10plus_geometry_profile,
                           repeat.sample_steady_ns).status == StableFrameStatus::duplicate,
            "same source circle with new receipt time charged again");
    ++e.graph.sequence;
    require(e.core.apply_graph(e.core.revision(), e.graph), "graph update failed");
    require(e.core.surface_quality(site).confidence == 1, "duplicate ray or graph charged again");
    e.wall({0,0});
    require(e.core.surface_quality(site).confidence == 2 && !e.core.cell(site).stable,
            "candidate crossing erased or confirmed too soon");
    e.wall({0,0});
    require(e.core.cell(site).stable,"candidate failed to resume");
}

void check_score_cut() {
    Episode e;
    for (int i=0; i<5; ++i) e.wall({0,0});
    // Four crossings on A, three on B. A separate segment has two hits
    // followed by a miss, all at the same cut.
    for (int i=0; i<4; ++i) {
        std::vector<GeometryBeam> rays{{0,BeamKind::hit,{0,1.365},Point{5,1.365}}};
        if (i<3) rays.push_back({2,BeamKind::hit,{0,.105},Point{5,.105}});
        if (i==1 || i==2) for (unsigned j=0; j<12; ++j)
            rays.push_back({10+j,BeamKind::hit,{0,0},Point{2.415,-1.485+.045*j}});
        require(e.send(std::move(rays),&n10plus_geometry_profile)==StableFrameStatus::applied,
                "mixed confidence cut rejected");
    }
    const auto cp = e.core.capture_checkpoint();
    const CellRuntimeBinding binding{"map",1,e.scan.key.sequence,std::string(64,'a'),"boot",true};
    const auto runtime = e.core.capture_runtime().encode(binding,16*1024*1024);
    auto resumed = CellEvidence::restore_checkpoint(cp,cp.graph,runtime,binding,16*1024*1024);
    for (const auto* core : {&e.core,resumed.get()}) {
        require(core->surface_quality({133,45}).confidence == 1 && core->cell({133,45}).candidate &&
                core->surface_quality({133,3}).confidence == 2 && core->cell({133,3}).stable &&
                core->surface_quality({80,-50}).confidence == 1.5,"runtime changed mixed scores");
    }
    for (int i=0; i<2; ++i) {
        e.wall({0,0});
        require(resumed->consume(resumed->revision(),{1,"a",e.pose},e.scan,&n10plus_geometry_profile,
                                 e.scan.sample_steady_ns).status == StableFrameStatus::applied &&
                semantic_checkpoint(*resumed) == semantic_checkpoint(e.core) &&
                resumed->display_grid()->pixels == e.core.display_grid()->pixels &&
                resumed->surface_quality({133,45}).confidence == 2+i &&
                resumed->surface_quality({133,3}).confidence == 3+i &&
                resumed->surface_quality({80,-50}).confidence == 1.-.5*i,
                "restored confidence diverged");
    }
}

void check_projection_upgrade() {
    Episode e;
    auto cp = e.core.capture_checkpoint();
    cp.format_version = 3;
    cp.graph.anchors.at("a") = {{.012, .012}, 0};
    FreeMask bit{};
    bit.front() = 1;
    // Neither isolated bit fully covers a world cell. The old checksum is all unknown.
    cp.free_tiles = {{"a", {0, 0}, bit, FreeLayer::measured},
                     {"a", {3, 0}, bit, FreeLayer::inferred}};
    auto direct = CellEvidence::restore_checkpoint(decode_checkpoint(encode_checkpoint(cp)), cp.graph);
    const CellRuntimeBinding binding{"map", 1, 1, std::string(64, 'a'), "boot"};
    const auto reopen = [&](const CellEvidence& owner) {
        auto saved = decode_checkpoint(encode_checkpoint(owner.capture_checkpoint()));
        return CellEvidence::restore_checkpoint(saved, saved.graph,
            owner.capture_runtime().encode(binding, 8*1024*1024), binding, 8*1024*1024);
    };
    auto restored = reopen(*direct);
    const auto feed = [&](unsigned version, bool oversized = false) {
        auto& scan = e.scan;
        scan.map_write_version = version;
        ++scan.key.sequence;
        scan.key.ros_stamp_ns += 100'000'000;
        scan.sample_steady_ns = scan.received_steady_ns = scan.key.ros_stamp_ns;
        scan.beams = {{0, BeamKind::clear, {.015, -.585}, Point{1.015, -.585}}};
        if (oversized) scan.beams.push_back({1, BeamKind::clear, {1000, 1000}, Point{1000.03, 1000}});
        for (auto* owner : {direct.get(), restored.get()}) {
            const auto status = owner->consume(owner->revision(), {1, "a", e.pose}, scan, nullptr,
                                               scan.sample_steady_ns).status;
            require(status == (oversized ? StableFrameStatus::capacity : StableFrameStatus::applied),
                    "unexpected result during projection upgrade");
        }
        require(semantic_checkpoint(*direct) == semantic_checkpoint(*restored), "replay digest changed");
    };
    for (int i = 0; i < 3; ++i) {
        feed(3);
        require(direct->capture_checkpoint().format_version == 3 && !direct->cell({0,0}).measured
                && !direct->cell({96,0}).inferred, "old journal adopted centre sampling");
    }
    restored = reopen(*direct);
    const auto before = semantic_checkpoint(*direct);
    const auto display = direct->display_grid();
    feed(4, true);
    require(before == semantic_checkpoint(*direct) && direct->display_grid() == display,
            "rejected scan published a partial migration");
    feed(4);
    require(direct->capture_checkpoint().format_version == 4 && direct->cell({0,0}).measured
            && direct->cell({96,0}).inferred && direct->display_grid() != display,
            "upgrade missed an unchanged tile or cached display");
    const auto migrated = direct->persistent_revision();
    restored = reopen(*direct);
    feed(4);
    require(direct->persistent_revision() == migrated, "unchanged frame migrated the same masks again");
    require(direct->display_grid()->pixels == restored->display_grid()->pixels, "reopened v4 display differs");
}

void check_old_tail_upgrade() {
    Episode e;
    e.scan.map_write_version = 0;
    e.scan.association = GeometryAssociation::shape_only;
    for (int i=0; i<3; ++i) e.wall({0,0});
    e.scan.association = GeometryAssociation::direct_overlap;
    e.scan.map_write_version = 1;
    e.wall({0,0});
    auto beams = e.scan.beams;
    for (unsigned j=0; j<12; ++j)
        beams.push_back({100+j,BeamKind::hit,{0,0},Point{2.415,-1.485+.045*j}});
    for (int i=0; i<2; ++i) require(e.send(beams,&n10plus_geometry_profile)==StableFrameStatus::applied,
                                    "old tail rejected");
    const auto cp = e.core.capture_checkpoint();
    const CellRuntimeBinding binding{"map",1,e.scan.key.sequence,std::string(64,'a'),"boot",false};
    const auto runtime = e.core.capture_runtime().encode(binding,16*1024*1024);
    auto resumed = CellEvidence::restore_checkpoint(cp,cp.graph,runtime,binding,16*1024*1024);
    require(resumed->capture_runtime().encode(binding,16*1024*1024) == runtime &&
            !resumed->surface_quality({133,45}).confidence, "old runtime rewritten");
    e.scan.map_write_version = current_map_write_version;
    require(e.send(beams,&n10plus_geometry_profile)==StableFrameStatus::applied &&
            resumed->consume(resumed->revision(),{1,"a",e.pose},e.scan,&n10plus_geometry_profile,
                             e.scan.sample_steady_ns).status == StableFrameStatus::applied,
            "upgrade rejected");
    require(resumed->surface_quality({133,45}).confidence == 4 &&
            resumed->surface_quality({80,-50}).confidence == 1 &&
            !resumed->cell({80,-50}).stable && semantic_checkpoint(*resumed)==semantic_checkpoint(e.core),
            "upgrade borrowed old candidate votes or reset stable membership");
}

void check_map_write() {
    Episode e;
    for (int i = 0; i < 8; ++i) e.wall({0, 0}, 4.012);
    const auto original = e.core.capture_checkpoint();
    e.core.begin_epoch();
    e.pose = {{.03, -.01}, .002};
    const auto prior = synthetic::inverse(e.pose);
    const AnchorPose2D drift{{.018, -.006}, .001};
    const auto fit = AnchorPose2D{synthetic::project(prior, synthetic::inverse(drift).translation),
                                  prior.yaw - drift.yaw};
    require(!map_write_delta(prior, fit, false, 1, 2), "graph revision reused a pre-SDK fit");
    std::unique_ptr<CellEvidence> resumed;
    for (unsigned i = 0; i < 10; ++i) {
        const bool registered = i % 3 == 0;
        const auto raw = [&](Point p) {
            const auto logical = synthetic::project(e.pose, p);
            return registered ? logical : synthetic::project(drift, logical);
        };
        const Point origin{.05 * i, 0};
        auto scan = e.scan;
        scan.beams.clear();
        for (unsigned j = 0; j < 68; ++j)
            scan.beams.push_back({j, BeamKind::hit, raw(origin), raw({4.028, .015 + .045*j})});
        scan.beams.push_back({68, BeamKind::clear, raw(origin), raw({4., -1.})});
        auto write = scan;
        const auto delta = map_write_delta(prior, fit, registered, 1, 1);
        require(bool(delta) != registered, "wrong SDK precedence");
        if (delta) apply_map_write(write, *delta);
        for (const auto& beam : write.beams) {
            const auto start = synthetic::project(prior, beam.origin_odom);
            const auto end = synthetic::project(prior, *beam.endpoint_odom);
            const Point expected = beam.kind == BeamKind::clear ? Point{4., -1.} : Point{4.028, .015 + .045*beam.index};
            require(std::hypot(start.x - origin.x, start.y - origin.y) < 1e-12 &&
                    std::hypot(end.x - expected.x, end.y - expected.y) < 1e-12, "write segment moved twice");
        }
        require(e.send(std::move(write.beams), &n10plus_geometry_profile) == StableFrameStatus::applied,
                "moving write rejected");
        require(e.core.cell({133,45}).stable && !e.core.cell({134,45}).stable &&
                !e.core.cell({134,45}).candidate, "reacquired reference expanded");
        if (resumed) {
            scan.key = e.scan.key;
            scan.sample_steady_ns = scan.received_steady_ns = e.scan.sample_steady_ns;
            if (delta) apply_map_write(scan, *delta);
            require(resumed->consume(resumed->revision(), {1, "a", e.pose}, scan,
                    &n10plus_geometry_profile, scan.sample_steady_ns).status == StableFrameStatus::applied &&
                    semantic_checkpoint(*resumed) == semantic_checkpoint(e.core) &&
                    resumed->display_grid()->pixels == e.core.display_grid()->pixels &&
                    resumed->surface_quality({133,45}).recent_hits == e.core.surface_quality({133,45}).recent_hits,
                    "replayed write differed from uninterrupted surface");
        } else if (i == 4) {
            const auto cp = e.core.capture_checkpoint();
            const CellRuntimeBinding binding{"map", 1, e.scan.key.sequence, std::string(64,'a'), "boot"};
            const auto runtime = e.core.capture_runtime().encode(binding, 16*1024*1024);
            resumed = CellEvidence::restore_checkpoint(cp, cp.graph, runtime, binding, 16*1024*1024);
        }
    }
    const auto final = e.core.capture_checkpoint();
    require(e.core.surface_quality({133,45}).recent_hits == 5, "repeat statistics did not follow stable endpoint");
    require(final.supports.size() == original.supports.size() &&
            final.supports.begin()->second.member.geometry.local_endpoints.front().x == 4.012,
            "stable support moved or duplicated");
}

void check_stable_reacquisition_does_not_duplicate_content() {
    Episode e;
    for (unsigned i = 0; i < 18; ++i) e.wall({0, 0});
    for (unsigned i = 0; i < 18; ++i) e.wall({0, 2});
    const auto saved = e.core.persistent_revision();
    require(e.send({}, &n10plus_geometry_profile, 500'000'000) == StableFrameStatus::applied, "reacquisition pause failed");
    for (unsigned i = 0; i < 18; ++i) e.wall({0, 0});
    for (unsigned i = 0; i < 18; ++i) e.wall({0, 2});
    require(e.core.persistent_revision() == saved, "reacquired stable cells duplicated persistent support content");
    for (unsigned i = 1; i <= 12; ++i) e.wall({0, 2}, 4.005 + .12 * i);
    require(!e.core.cell({133, 45}).stable, "reacquisition lost the existing support's motion revocation binding");
}

void check_candidate_display_is_independent_of_durable_cut() {
    Episode e;
    // Before three independent hits only the runtime candidate is visible.
    const auto occupancy = e.core.raster().grid;
    const auto before = e.core.display_grid();
    const auto persistent = e.core.persistent_revision();
    e.wall({0, 0});
    const auto after = e.core.display_grid();
    require(e.core.raster().grid == occupancy, "candidate changed public occupancy bytes");
    require(after->version > before->version && after->pixels != before->pixels,
            "candidate-only change failed to publish a new classification identity");
    require(e.core.persistent_revision() == persistent, "candidate-only change triggered persistent save");
    const auto cp = e.core.capture_checkpoint();
    require(cp.supports.empty() && cp.format_version == 4 && cp.resolution_m == .03,
            "runtime candidate leaked into durable v4 support evidence");
    const auto restored = CellEvidence::restore_checkpoint(decode_checkpoint(encode_checkpoint(cp)), cp.graph);
    require(!restored->cell({133, 45}).candidate && !restored->cell({133, 45}).stable,
            "candidate came back as archived stable evidence");
    const auto packet = encode_cell_display(*after, .03, e.graph.sequence);
    require(packet.size() == after->pixels.size() + 68, "private display envelope has an inconsistent size");
    if (const auto output = std::getenv("MV_CELL_CUT")) {
        std::ofstream display(std::string(output) + ".display", std::ios::binary);
        display.write(reinterpret_cast<const char*>(packet.data()), packet.size());
    }
}

void check_repeated_support_cell() {
    Episode e;
    for (unsigned i = 0; i < 10; ++i) e.wall({0,0});
    auto cp = e.core.capture_checkpoint();
    require(!cp.supports.empty(), "missing stable support");
    auto clean = CellEvidence::restore_checkpoint(cp, cp.graph);
    auto& g = cp.supports.begin()->second.member.geometry;
    const auto cell = g.local_cells.front();
    g.local_cells.push_back(cell);
    g.local_endpoints.push_back({(cell.x + .25) * .03, (cell.y + .75) * .03});
    auto restored = CellEvidence::restore_checkpoint(decode_checkpoint(encode_checkpoint(cp)), cp.graph);
    cp.cut_revision = 0;
    require(semantic_checkpoint(*restored) == encode_checkpoint(cp), "terminal proof changed before write");
    require(restored->persistent_pixels() == e.core.persistent_pixels(), "duplicate changed occupancy");
    e.wall({0,0});
    const auto advance = [&](CellEvidence& owner) {
        require(owner.consume(owner.revision(), {1,"a",e.pose}, e.scan, &n10plus_geometry_profile,
                              e.scan.sample_steady_ns).status == StableFrameStatus::applied,
                "restored owner refused continuation");
    };
    e.scan.map_write_version = 4;
    advance(*clean);
    advance(*restored);
    const auto old = restored->capture_checkpoint();
    require(old.supports.at(cp.supports.begin()->first).member.geometry.local_cells == g.local_cells,
            "old journal replay changed recorded geometry");
    e.wall({0,0});
    e.scan.map_write_version = current_map_write_version;
    advance(*clean);
    advance(*restored);
    const auto next = restored->capture_checkpoint();
    require(semantic_checkpoint(*restored) == semantic_checkpoint(*clean), "duplicate survived first write");
    const CellRuntimeBinding binding{"map", 1, 12, std::string(64, 'b'), "epoch"};
    const auto runtime = restored->capture_runtime().encode(binding, 8*1024*1024);
    auto reopened = CellEvidence::restore_checkpoint(next, next.graph, runtime, binding, 8*1024*1024);
    require(semantic_checkpoint(*reopened) == semantic_checkpoint(*clean), "reopened map diverged");

    g.local_endpoints.back().x += .03;
    try {
        CellEvidence::restore_checkpoint(cp, cp.graph);
        throw std::runtime_error("invalid duplicate endpoint hidden by merge");
    } catch (const std::invalid_argument&) {}
}

void check_v4_same_cut_roundtrip_and_watermarks() {
    Episode e;
    for (unsigned i = 0; i < 3; ++i)
        e.send({{0, BeamKind::clear, {.015, -.585}, Point{5.015, -.585}}});
    for (unsigned i = 0; i < 3; ++i)
        e.send({{0, BeamKind::hit, {3.615, -.885}, Point{3.615, -.285}}}, nullptr, 500'000'000);
    for (unsigned i = 0; i < 18; ++i) e.wall({0, 0});
    for (unsigned i = 0; i < 6; ++i) e.wall({0, 2});
    require(e.core.cell({40, -20}).inferred && e.core.cell({120, -20}).measured
                && e.core.cell({133, 45}).stable, "v4 fixture does not contain I/M/S");
    const auto cp = e.core.capture_checkpoint();
    const auto bytes = encode_checkpoint(cp);
    auto decoded = decode_checkpoint(bytes);
    require(decoded.format_version == 4 && decoded.resolution_m == .03 && decoded.inferred_rays.empty(),
            "v4 format failed to isolate cell evidence from historical ray sources");
    const auto lidar = e.core.persistent_pixels();
    std::vector<std::uint8_t> depth(lidar.size());
    depth.back() = 3;
    auto dual = bind_depth(cp, lidar, depth);
    auto packet = encode_checkpoint(dual);
    if (const auto output = std::getenv("MV_CELL_CUT")) {
        std::ofstream payload(std::string(output) + "-dual.fixed", std::ios::binary);
        payload.write(reinterpret_cast<const char*>(packet.data()), packet.size());
        const auto display = encode_cell_display(*e.core.display_grid(), .03, e.graph.sequence, &depth);
        std::ofstream live(std::string(output) + "-dual.display", std::ios::binary);
        live.write(reinterpret_cast<const char*>(display.data()), display.size());
    }
    auto layers = split_checkpoint(decode_checkpoint(packet));
    require(layers.second == depth && encode_checkpoint(layers.first) == bytes, "lost depth or lidar binding");
    require(CellEvidence::restore_checkpoint(layers.first, e.graph)->persistent_pixels() == lidar,
            "reconstructed lidar changed");
    packet.back() ^= 0x10;
    try {
        decode_checkpoint(packet);
        throw std::runtime_error("changed depth accepted");
    } catch (const std::invalid_argument&) {}
    auto unknown = bytes;
    unknown[8] = 6;  // First byte of the little-endian format version.
    try {
        decode_checkpoint(unknown);
        throw std::runtime_error("unknown fixed format admitted");
    } catch (const std::invalid_argument&) {
    }
    auto loaded = e.graph;
    loaded.reference_generation = "reloaded";
    ++loaded.sequence;
    auto restored = CellEvidence::restore_checkpoint(decoded, loaded);
    require(restored->cell({40, -20}).inferred && restored->cell({120, -20}).measured
                && restored->cell({133, 45}).stable, "v4 same-cut restore changed I/M/S");
    require(restored->persistent_pixels() == e.core.persistent_pixels(), "v4 checksum does not bind durable classes");
    auto damaged = decoded;
    damaged.resolution_m = .05;
    bool rejected = false;
    try { encode_checkpoint(damaged); } catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "v4 admitted a 5cm checkpoint");
    damaged = decoded;
    damaged.raster_checksum ^= 1;
    rejected = false;
    try { CellEvidence::restore_checkpoint(damaged, loaded); } catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "v4 restored a raster checksum from a different cut");
    for (unsigned i = 0; i < 3; ++i) {
        const auto stamp = 20'000'000'000ULL + i * 100'000'000;
        GeometryScan scan{{{"newboot", "laser", 1, 1}, i + 1, stamp, "reloaded", {}, {}}, stamp, stamp, 0,
            "newboot", "laser", {{0, BeamKind::clear, {.015, -.555}, Point{5.015, -.555}}}};
        require(restored->consume(restored->revision(), {loaded.sequence, "a", e.pose}, scan, nullptr, stamp).status
                    == StableFrameStatus::applied, "restored owner refused fresh inference");
    }
    require(restored->persistent_revision() > cp.evidence_revision,
            "restart reused a small runtime cut revision as a persistent watermark");
    if (const auto output = std::getenv("MV_CELL_CUT")) {
        std::ofstream payload(std::string(output) + ".fixed", std::ios::binary);
        payload.write(reinterpret_cast<const char*>(bytes.data()), bytes.size());
        const auto pixels = e.core.persistent_pixels();
        std::ofstream raster(std::string(output) + ".fixed-grid", std::ios::binary);
        raster.write(reinterpret_cast<const char*>(pixels.data()), pixels.size());
    }
}

void check_product_owner_rejects_historical_scale() {
    MappingEvidence fresh;
    require(fresh.cell_mode(), "fresh product owner did not select 3cm cells");
    const StableGraphCut graph{1, "map", std::string(64, 'a'), {{"a", {{0, 0}, 0}}}, {}};
    require(fresh.apply_graph(fresh.revision(), graph), "fresh facade graph rejected");
    require(fresh.capture_checkpoint().format_version == 3 && fresh.resolution() == .03,
            "empty baseline changed before the first journal write");
    StableEvidence historical({0, 0}, {{0, 0}, {1, 1}});
    require(historical.apply_graph(historical.revision(), graph), "historical fixture graph rejected");
    for (unsigned version : {1u, 2u}) {
        auto old = historical.capture_checkpoint();
        old.format_version = version;
        const auto bytes = encode_checkpoint(old);
        try {
            MappingEvidence::restore_checkpoint(decode_checkpoint(bytes), graph);
            throw std::runtime_error("historical checkpoint admitted");
        } catch (const std::invalid_argument&) {
        }
        require(encode_checkpoint(old) == bytes, "reading historical format rewrote its source bytes");
    }
}

void check_large_candidate_cut() {
    Episode e;
    // One connected contour. Synthetic coincident origins isolate the candidate
    // window from ray length and occlusion. Corners are deliberately ambiguous.
    std::vector<GeometryBeam> beams;
    for (int y = 0; y < 316; ++y) {
        for (int i = 0; i < 320; ++i) {
            const Point p{((y % 2 ? 319 - i : i) + .5) * .03, (y + .5) * .03};
            beams.push_back({beams.size(), BeamKind::hit, p, p, 0.0});
        }
    }
    require(e.send(std::move(beams), &n10plus_geometry_profile) == StableFrameStatus::applied,
            "large candidate frame rejected");
    constexpr std::size_t budget = 32u << 20;
    const CellRuntimeBinding binding{"map",7,1,std::string(64,'a'),"epoch"};
    const auto cp = e.core.capture_checkpoint();
    const auto bytes = e.core.capture_runtime().encode(binding, budget);
    auto restored = CellEvidence::restore_checkpoint(cp, cp.graph, bytes, binding, budget);
    std::size_t count = 0;
    for (int y = 0; y < 316; ++y)
        for (int x = 0; x < 320; ++x)
            count += restored->cell({x,y}).candidate;
    require(count > 100'000, "candidate runtime was truncated");
}

void check_confirmation_gap() {
    Episode e;
    const GeometryBeam clear{0, BeamKind::clear, {.015,.015}, Point{5.015,.015}};
    for (int i=0; i<2; ++i) e.send({clear});
    e.send({{0, BeamKind::clear, {0,0}, Point{1e6,0}}});
    const auto failed = e.core.consume(e.core.revision(), {1,"a",e.pose}, e.scan, nullptr,
                                       e.scan.sample_steady_ns);
    require(failed.rejection && std::string(failed.rejection) == "ray_span", "wrong ray refusal");
    e.core.interrupt_confirmation();
    for (int i=1; i<=3; ++i) {
        require(e.send({clear}) == StableFrameStatus::applied, "gap stopped mapping");
        require(e.core.cell({120,0}).inferred == (i==3), "clear bridged gap");
    }
    Episode wall;
    wall.wall({0,0});
    wall.wall({0,0});
    auto bad = wall.scan.beams;
    bad.push_back({100, BeamKind::clear, {1000,1000}, Point{1000.03,1000}});
    wall.send(bad, &n10plus_geometry_profile);
    const auto late = wall.core.consume(wall.core.revision(), {1,"a",wall.pose}, wall.scan,
                                        &n10plus_geometry_profile, wall.scan.sample_steady_ns);
    require(late.rejection && std::string(late.rejection) == "raster_extent", "wrong late refusal");
    wall.core.interrupt_confirmation();
    wall.wall({0,2});
    require(!wall.core.cell({133,45}).stable, "wall bridged rejected frame");
}

void check_late_capacity_failure_keeps_staged_confirmation_out_of_archive() {
    Episode e;
    for (unsigned i = 0; i < 2; ++i) e.wall({0, 0});
    const auto before = encode_checkpoint(e.core.capture_checkpoint());
    std::vector<GeometryBeam> beams;
    for (unsigned i = 0; i < 68; ++i)
        beams.push_back({i, BeamKind::hit, {0, 2}, Point{4.005, .015 + .045 * i}});
    // Individually valid short ray; only the final combined raster extent is oversized.
    beams.push_back({100, BeamKind::clear, {1000, 1000}, Point{1000.03, 1000}});
    require(e.send(beams, &n10plus_geometry_profile) == StableFrameStatus::capacity,
            "late capacity fixture did not reach the raster transaction boundary");
    require(encode_checkpoint(e.core.capture_checkpoint()) == before && !e.core.cell({133, 45}).stable,
            "staged S or metadata escaped a failed raster transaction");
    e.scan.beams.pop_back();
    require(e.core.consume(e.core.revision(), {1, "a", e.pose}, e.scan, &n10plus_geometry_profile,
                           e.scan.sample_steady_ns).status == StableFrameStatus::applied
                && e.core.cell({133, 45}).stable, "same-stamp retry lost the staged third-hit confirmation");
}
}  // namespace

int main() {
    using Test = std::pair<const char*,void(*)()>;
    const Test tests[] = {
        {"repeated_support_cell",check_repeated_support_cell},
        {"terrain",check_terrain_cut},
        {"moving",check_moving_offset},
        {"map_write",check_map_write},
        {"wall_edge_free", check_wall_edge_free},
        {"protected_observations", check_protected_observations},
        {"half_points",check_half_points_after_miss},
        {"candidate_crossing",check_candidate_crossing},
        {"score_cut",check_score_cut},
        {"projection_upgrade",check_projection_upgrade},
        {"old_tail",check_old_tail_upgrade},
        {"stationary",check_stationary_yaw},
        {"single_wall",check_single_wall},
        {"parallel_tie",check_parallel_tie},
        {"occluded_corridor",check_occluded_corridor},
        {"tracking",check_tracking_consistency},
        {"sustained",check_sustained_conflicts},
        {"new_epoch", check_new_epoch_after_movement},
        {"check_runtime_cut_preserves_partial_view", check_runtime_cut_preserves_partial_view},
        {"check_candidate_visibility_and_finite_ray", check_candidate_visibility_and_finite_ray},
        {"check_stationary_room_range_jitter", check_stationary_room_range_jitter},
        {"check_local_segment_second_view", check_local_segment_second_view},
        {"check_single_origin_rotation_noise_and_second_view", check_single_origin_rotation_noise_and_second_view},
        {"check_adjacent_independent_surface_and_new_extension", check_adjacent_independent_surface_and_new_extension},
        {"check_room_view_transition_retains_only_live_track_evidence", check_room_view_transition_retains_only_live_track_evidence},
        {"check_unbound_motion_retires_candidate_identity", check_unbound_motion_retires_candidate_identity},
        {"check_full_room_unoccluded_wall_stays_candidate", check_full_room_unoccluded_wall_stays_candidate},
        {"check_cell_inference_revocation_and_measured_retention", check_cell_inference_revocation_and_measured_retention},
        {"check_correction_and_atomic_failure", check_correction_and_atomic_failure},
        {"check_inference_cross_anchor_and_direction", check_inference_cross_anchor_and_direction},
        {"check_instance_scale_and_persistent_reprojection", check_instance_scale_and_persistent_reprojection},
        {"check_pause_without_scans_preserves_wall_and_view_observations", check_pause_without_scans_preserves_wall_and_view_observations},
        {"check_measured_bit_survives_stable_overlap", check_measured_bit_survives_stable_overlap},
        {"check_stable_reacquisition_does_not_duplicate_content", check_stable_reacquisition_does_not_duplicate_content},
        {"check_candidate_display_is_independent_of_durable_cut", check_candidate_display_is_independent_of_durable_cut},
        {"check_v4_same_cut_roundtrip_and_watermarks", check_v4_same_cut_roundtrip_and_watermarks},
        {"check_product_owner_rejects_historical_scale", check_product_owner_rejects_historical_scale},
        {"check_large_candidate_cut", check_large_candidate_cut},
        {"check_confirmation_gap", check_confirmation_gap},
        {"check_late_capacity_failure_keeps_staged_confirmation_out_of_archive", check_late_capacity_failure_keeps_staged_confirmation_out_of_archive},
    };
    unsigned failed=0;
    for (const auto& [name,test]:tests) {
        try { test(); }
        catch(const std::exception& e) { ++failed;std::cerr << name << ": " << e.what() << char(10); }
    }
    if (!failed) std::cout << "cell evidence regression passed\n";
    return failed ? 1 : 0;
}
