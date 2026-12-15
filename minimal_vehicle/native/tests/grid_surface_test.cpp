#include "cell_evidence_fixture.hpp"
#include "adaptive_trajectory.hpp"
#include "tracking_consistency.hpp"
#include "sweep_geometry.hpp"
#include "../../../driver/lidar/lslidar_driver/include/lslidar_driver/deskew/deskew.hpp"
#include <iostream>
#include <algorithm>
#include <fstream>
using namespace minimal_vehicle::native;
using namespace cell_fixture;

namespace {
struct Echo {
    static constexpr int HIT=1, CLEAR=2;
    int packet, group, echo, state, raw_mm;
    double angle=0, time=1, received_at=1, time_uncertainty=.003;
    int intensity=0, start_angle=0, end_angle=950;
};
struct Result {
    int state;
    bool geometry_valid;
    double origin_x, origin_y, endpoint_x, endpoint_y;
    double position_uncertainty, yaw_uncertainty=0, origin_yaw=0;
};
struct Circle {
    struct { std::vector<Echo> beams; double end_time=1; } raw;
    std::vector<Result> beams;
};

void curved_transition() {
    constexpr double cell = .03, radius = 1.2;
    FixedGrid grid{{{0, 0}, {300, 300}}, {-4.515, -4.515}, 1, std::vector<std::uint8_t>(90000, 1)};
    std::vector<Point> truth;
    const auto add = [&](Point p) {
        truth.push_back(p);
        const int x = static_cast<int>((p.x - grid.origin.x) / cell);
        const int y = static_cast<int>((p.y - grid.origin.y) / cell);
        grid.pixels[y * 300 + x] = 4;
    };
    for (int i = -90; i < 0; ++i) add({3., i * cell});
    for (int i = 0; i <= 100; ++i)
        add({1.8 + radius * std::cos(i * .015), radius * std::sin(i * .015)});

    TrackingConsistency tracking;
    double radial_sq = 0, pose_sq = 0, yaw_sq = 0;
    unsigned arcs = 0;
    constexpr unsigned frames = 8;
    for (unsigned k = 1; k <= frames; ++k) {
        const Point body{.05 * k, -.3 + .06 * k};
        const AnchorPose2D prior{{.065, -.05}, .012};
        std::vector<GeometryBeam> beams;
        for (const auto& p : truth) {
            const auto noise = .006 * std::sin(beams.size() * 1.37 + k);
            beams.push_back({beams.size(), BeamKind::hit, body, Point{p.x + noise, p.y - noise}, .006});
        }
        const auto step = tracking.observe(grid, cell, prior, body, beams, k * 100'000'000ULL, k);
        const auto pose = step.anchor.value_or(prior);
        const auto project = [&](Point p) {
            const auto c = std::cos(pose.yaw), s = std::sin(pose.yaw);
            return Point{pose.translation.x + c * p.x - s * p.y, pose.translation.y + s * p.x + c * p.y};
        };
        const auto actual = project(body);
        pose_sq += std::pow(actual.x - body.x, 2) + std::pow(actual.y - body.y, 2);
        yaw_sq += pose.yaw * pose.yaw;
        for (const auto& beam : beams) {
            if (truth[beam.index].y < 0) continue;
            const auto q = project(*beam.endpoint_odom);
            radial_sq += std::pow(std::hypot(q.x - 1.8, q.y) - radius, 2);
            ++arcs;
        }
    }
    std::cout << "arc rms_radius_m=" << std::sqrt(radial_sq / arcs)
              << " pose_m=" << std::sqrt(pose_sq / frames) << " yaw_rad=" << std::sqrt(yaw_sq / frames) << '\n';
    require(std::sqrt(radial_sq / arcs) < cell / 2 && std::sqrt(pose_sq / frames) < cell / 2 &&
            std::sqrt(yaw_sq / frames) * 3 < cell / 2, "arc-to-line transition lost curvature or pose");
}

void arc_candidate_geometry() {
    // Replay the fixed trajectory through the two mutually inconsistent
    // returns. Each individually fits the original point in (119,39).
    const auto trace = synthetic::generate("arc");
    CellEvidence map{{0,0}, {{-50,-100},{220,180}}, .03};
    StableGraphCut graph{1,"map",std::string(64,'a'),{},{}};
    for (const auto& frame : trace.circles)
        if (frame.registration) graph.anchors.emplace(std::to_string(frame.scan.key.sequence), AnchorPose2D{});
    require(map.apply_graph(0,graph), "arc graph rejected");
    StableBasis basis{1,"",{}};
    for (const auto& frame : trace.circles) {
        const auto n = frame.scan.key.sequence;
        if (frame.registration) basis = {1,std::to_string(n),frame.drift};
        require(map.consume(map.revision(),basis,frame.scan,&n10plus_geometry_profile,
                            frame.scan.sample_steady_ns).status == StableFrameStatus::applied,
                "arc scan rejected");
        if (n == 23) require(map.surface_quality({119,39}).confidence == 1.5, "arc candidate missed");
        if (n == 24) {
            require(map.surface_quality({119,39}).confidence == 1,
                    "incompatible arc return borrowed confidence");
            break;
        }
    }
}

void trim_and_extend_wall() {
    Episode e;
    for (int i = 0; i < 8; ++i) e.wall({0, 0});
    require(e.core.cell({133, 3}).stable, "missing initial wall edge");
    require(!e.core.cell({133, 104}).stable && !e.core.cell({133, 105}).stable,
            "extension already present before the scan");
    // The through-ray qualifies as the opposite end reaches its third hit.
    for (int frame = 0; frame < 4; ++frame) {
        std::vector<GeometryBeam> beams{{0, BeamKind::hit, {0, .105}, Point{5, .105}}};
        const unsigned end = frame < 1 ? 68 : 71;
        for (unsigned i = 7; i < end; ++i)
            beams.push_back({i, BeamKind::hit, {0, 0}, Point{4.005, .015 + .045 * i}});
        require(e.send(std::move(beams), &n10plus_geometry_profile) == StableFrameStatus::applied,
                "same-frame wall update rejected");
    }
    require(!e.core.cell({133, 3}).stable, "crossed wall edge retained");
    require(e.core.cell({133, 45}).stable, "unchanged wall segment removed");
    require(e.core.cell({133, 104}).stable && e.core.cell({133, 105}).stable,
            "confirmed extension missing");
}

void no_return() {
    Circle pair;
    namespace deskew = lslidar_driver::deskew;
    deskew::BeamTiming timing("fixture", 10, .15, 50);
    std::optional<deskew::Sweep> sweep;
    for (int start : {35000,0,17000,35000,0}) {
        std::array<unsigned char,108> packet{0xa5,0x5a};
        packet[5]=start>>8; packet[6]=start&255;
        packet[105]=(start+950)>>8; packet[106]=(start+950)&255;
        for (int i=0;i<107;++i) packet.back()+=packet[i];
        if (auto next=timing.accept(packet,1)) sweep=std::move(next);
    }
    require(sweep && sweep->beams.size()==96,"unexpected missing-packet fill");
    const auto result=deskew::compensate(*sweep,{1,{{0,{}},{1,{}}}},{.015,.015,0});
    // Capture one firing with the raw and compensated fields carried by v3.
    for (int i : {0,1}) {
        const auto& b=result->beams[i];
        const auto& r=b.raw;
        pair.raw.beams.push_back({int(r.packet),r.group,r.echo,int(r.state),r.raw_mm,r.angle,
            r.time,r.received_at,r.time_uncertainty,r.intensity,r.start_angle,r.end_angle});
        pair.beams.push_back({int(b.state),b.geometry_valid,b.origin.x,b.origin.y,
            b.endpoint.x,b.endpoint.y,b.position_uncertainty,b.yaw_uncertainty,b.origin.yaw});
    }
    const auto rays=[](const Circle& s) {
        return sweep_geometry(s,[](double x,double y) { return Point{x,y}; });
    };
    // A masked body hit keeps the physical millimetres in v3. It supplies
    // neither a measured crossing nor a vote towards dual-zero inference.
    auto occluded = pair;
    occluded.raw.beams[0].raw_mm = 200;
    occluded.raw.beams[0].intensity = 17;
    for (int i : {0,1}) {
        occluded.raw.beams[i].state = 0;
        occluded.beams[i] = {};
    }
    Episode hidden;
    for (int i=0; i<3; ++i) {
        const auto empty = rays(occluded);
        require(empty.size()==1 && empty[0].kind==BeamKind::invalid && !empty[0].endpoint_odom,
                "self plus zero produced a ray");
        require(hidden.send(empty,&n10plus_geometry_profile)==StableFrameStatus::applied,
                "occluded circle failed");
    }
    require(hidden.core.free_tiles().empty(),"occluded echoes generated free space");
    occluded.raw.beams[1].state=1;
    occluded.raw.beams[1].raw_mm=400;
    occluded.beams[1]={1,true,.015,.015,.415,.015,0};
    const auto external=rays(occluded);
    require(external.size()==1 && external[0].kind==BeamKind::hit && external[0].index==1,
            "recorded self echo hid a valid external hit");
    const auto clear=rays(pair);
    require(clear.size()==1 && clear.front().kind==BeamKind::clear,"missing paired clear");
    Episode e;
    for (int i=1; i<=3; ++i) {
        require(e.send(clear,&n10plus_geometry_profile)==StableFrameStatus::applied,"clear rejected");
        require(e.core.cell({120,0}).inferred==(i==3) && !e.core.cell({168,0}).inferred,
                "wrong inference duration or distance");
    }
    const auto invalid=[&](Circle s) {
        for (const auto& ray : rays(s))
            require(ray.kind==BeamKind::invalid && !ray.endpoint_odom,"invalid clear escaped");
    };
    auto bad=pair;
    bad.raw.beams.pop_back(); bad.beams.pop_back(); invalid(bad);
    bad=pair; bad.raw.beams[1].packet++; invalid(bad);
    bad=pair; bad.raw.beams[1].intensity=1; invalid(bad);
    bad=pair; bad.raw.beams[0].raw_mm=106; invalid(bad);
    bad=pair; bad.raw.beams[0].time-=.001; invalid(bad);
    bad=pair; bad.raw.beams[1].angle=.01; invalid(bad);
    bad=pair; bad.raw.beams[0].time=bad.raw.beams[1].time=.5; invalid(bad);
    bad=pair; bad.raw.beams[0].end_angle=bad.raw.beams[1].end_angle=35999; invalid(bad);
    bad=pair; bad.beams[1].geometry_valid=false; invalid(bad);
    bad=pair; bad.beams[1].endpoint_x=4; invalid(bad);
    bad=pair; bad.beams[1].position_uncertainty=NAN; invalid(bad);
    bad=pair; bad.beams[0].endpoint_x=-4.985; bad.beams[1]=bad.beams[0]; invalid(bad);
    bad=pair;
    for (int i : {0,1}) {
        bad.raw.beams[i].state=0;
        bad.beams[i]={};
        invalid(bad); // mixed, then historical UNKNOWN/UNKNOWN
    }
    pair.raw.beams[1].state=1; pair.raw.beams[1].raw_mm=2000;
    pair.beams[1]={1,true,.015,.015,2.015,.015,0};
    const auto hit=rays(pair);
    require(hit.size()==1 && hit.front().kind==BeamKind::hit &&
            e.send(hit,&n10plus_geometry_profile)==StableFrameStatus::applied &&
            !e.core.cell({120,0}).inferred,"hit left inferred tail");
    require(e.core.cell({67,0}).classification() == CellClass::candidate_obstacle,
            "single measured return was displayed as free or dropped");
}

void compensated_wall() {
    Circle s;
    for (int i=0; i<68; ++i) {
        const auto y=.015+.045*i;
        const auto mm=std::lround(std::hypot(4.005,y)*1000);
        const auto scale=mm*.001/std::hypot(4.005,y);
        s.raw.beams.push_back({i/16,i%16,0,1,int(mm)});
        s.beams.push_back({1,true,0,0,4.005*scale,y*scale,.02});
        // Alternate empty and filtered near slots in the same replayed wall.
        s.raw.beams.push_back({i/16,i%16,1,0,i%2 ? 200 : 0});
        s.beams.push_back({});
    }
    const auto identity=[](double x,double y) {return Point{x,y};};
    const auto wall=sweep_geometry(s,identity);
    require(wall.size()==68 && wall[1].index==2,"echo holes split a wall");
    Episode episode;
    for (int i=0; i<2; ++i)
        require(episode.send(wall,&n10plus_geometry_profile)==StableFrameStatus::applied,"sweep failed");
    const auto cut=episode.core.capture_checkpoint();
    const CellRuntimeBinding binding{"map",1,2,std::string(64,'a'),"boot"};
    auto restored=CellEvidence::restore_checkpoint(cut,cut.graph,
        episode.core.capture_runtime().encode(binding,16*1024*1024),binding,16*1024*1024);
    require(episode.send(wall,&n10plus_geometry_profile)==StableFrameStatus::applied,"next sweep failed");
    require(restored->consume(restored->revision(),{1,"a",episode.pose},episode.scan,
        &n10plus_geometry_profile,episode.scan.sample_steady_ns).status==StableFrameStatus::applied,
        "restored sweep failed");
    require(restored->persistent_pixels()==episode.core.persistent_pixels() &&
            restored->display_grid()->pixels==episode.core.display_grid()->pixels &&
            restored->evidence_revision()==episode.core.evidence_revision(),"restored sweep diverged");
    require(episode.core.cell({133,45}).stable,"paired returns lost wall");

    Circle pair;
    pair.raw.beams={{1,0,0,1,5000},{1,0,1,1,4005}};
    pair.beams={{1,true,0,1.365,5,1.365,0},{1,true,0,1.365,4.005,1.365,.02}};
    auto moved=sweep_geometry(pair,[](double x,double y){ return Point{3-y,4+x}; });
    require(moved.size()==1 && moved[0].index==1 && moved[0].origin_odom.y==4 &&
            moved[0].endpoint_odom->y==4+4.005,"wrong near echo or duplicate lever arm");
    pair.beams[1].geometry_valid=false;
    auto missing=sweep_geometry(pair,identity);
    require(missing.front().kind==BeamKind::invalid,"far echo passed missing near hit");
    pair.beams[1].geometry_valid=true;
    for (double bad : {NAN, INFINITY}) {
        pair.beams[1].endpoint_x=bad;
        require(sweep_geometry(pair,identity).front().kind==BeamKind::invalid,
                "unusable near return produced free space");
    }
    pair.beams[1]={1,true,0,1.365,4.15,1.365,.16};
    pair.raw.beams[1].raw_mm=4150;
    auto uncertain=sweep_geometry(pair,identity);
    for (int i=0; i<40; ++i) {
        require(episode.send(i%2 ? missing : uncertain,&n10plus_geometry_profile)==StableFrameStatus::applied,
                "uncertain crossing rejected");
    }
    require(episode.core.cell({133,45}).stable,"uncertain hit cleared wall");
    pair.beams[1].position_uncertainty=0;
    const auto precise=sweep_geometry(pair,identity);
    for (int i=0; i<40; ++i)
        require(episode.send(precise,&n10plus_geometry_profile)==StableFrameStatus::applied,
                "precise crossing rejected");
    require(!episode.core.cell({133,45}).stable,"reliable crossing never cleared");
}
}

int main() {
    try {
        curved_transition();
        arc_candidate_geometry();
        trim_and_extend_wall();
        no_return();
        compensated_wall();
        Episode window;
        window.wall({0,0});window.wall({0,0});
        const auto cut=window.core.capture_checkpoint();
        const CellRuntimeBinding partial_binding{"map",1,2,std::string(64,'b'),"boot"};
        auto partial=CellEvidence::restore_checkpoint(cut,cut.graph,
            window.core.capture_runtime().encode(partial_binding,16*1024*1024),partial_binding,16*1024*1024);
        for(unsigned i=0;i<6;++i) {
            ++window.graph.sequence;window.graph.anchors["extra"+std::to_string(i)]={{10.,0},0};
            require(window.core.apply_graph(window.core.revision(),window.graph),"graph-only edit rejected");
        }
        auto duplicate=window.scan; ++duplicate.key.ros_stamp_ns;
        require(window.core.consume(window.core.revision(),{window.graph.sequence,"a",window.pose},duplicate,
            &n10plus_geometry_profile,duplicate.sample_steady_ns).status==StableFrameStatus::duplicate,
            "repeated sample was counted as independent scan");
        window.wall({0,0});
        require(window.core.cell({133,45}).stable,"graph edits displaced two genuine votes");
        require(partial->consume(partial->revision(),{1,"a",window.pose},window.scan,&n10plus_geometry_profile,
            window.scan.sample_steady_ns).status==StableFrameStatus::applied,"partial runtime next frame rejected");
        require(partial->cell({133,45}).stable,"runtime lost partial static confirmation");
        Episode expired;
        expired.wall({0,0});
        for(unsigned i=0;i<2;++i) require(expired.send({},&n10plus_geometry_profile)==StableFrameStatus::applied,"empty independent scan rejected");
        require(!expired.core.cell({133,45}).candidate,"zero confidence retained candidate");
        expired.wall({0,0});expired.wall({0,0});
        require(!expired.core.cell({133,45}).stable,"zero confidence reused expired votes");
        expired.wall({0,0});
        require(expired.core.cell({133,45}).stable,"fresh three votes did not confirm after expiry");
        Episode detail;
        for (const auto& frame : synthetic::generate("corner").circles) {
            auto rays = frame.scan.beams;
            if (frame.scan.key.sequence > 16) {
                // A real raised patch interrupts the vertical wall.
                for (unsigned i = 6; i <= 12; ++i) rays[i].endpoint_odom->x -= .06;
            }
            require(detail.send(std::move(rays), &n10plus_geometry_profile) == StableFrameStatus::applied,
                    "corner detail rejected");
        }
        require(detail.core.cell({131,9}).stable && detail.core.cell({133,20}).stable &&
                detail.core.cell({145,30}).stable && detail.core.cell({168,30}).stable &&
                detail.core.cell({67,-40}).stable, "raised patch, corner arms, extension or pillar lost");
        Episode corner;
        std::vector<GeometryBeam> corner_beams;
        for(unsigned i=0;i<31;++i)corner_beams.push_back({i,BeamKind::hit,{0,0},Point{4.005,.015+.03*i}});
        for(unsigned i=1;i<21;++i)corner_beams.push_back({30+i,BeamKind::hit,{0,0},Point{4.005+.03*i,.915}});
        for(unsigned i=0;i<5;++i) require(corner.send(corner_beams,&n10plus_geometry_profile)==StableFrameStatus::applied,"corner scan rejected");
        require(corner.core.cell({133,20}).stable && corner.core.cell({145,30}).stable,"corner arms not independently confirmed");
        require(!corner.core.cell({133,30}).stable,"turning vertex borrowed incompatible tangent votes");
        Episode e;
        e.wall({0,0},4.02-.008);
        require(!e.core.cell({133,45}).stable,"one frame confirmed wall");
        e.wall({0,0},4.02+.008);
        require(!e.core.cell({133,45}).stable,"two frames confirmed wall");
        e.wall({0,0},4.02-.008);
        require(e.core.cell({133,45}).stable,"three static cross-cell hits did not confirm");
        require(!e.core.cell({134,45}).stable,"alternating hits thickened wall");
        const auto snapshot=e.core.display_grid(); const auto pixels=snapshot->pixels;
        for(unsigned i=0;i<20;++i)e.wall({0,2},4.02+(i%2?.008:-.008));
        require(e.core.cell({133,45}).stable,"second view lost stable wall");
        require(snapshot->pixels==pixels,"old snapshot mutated");
        auto cp=e.core.capture_checkpoint();
        const CellRuntimeBinding binding{"map",1,23,std::string(64,'b'),"boot"};
        auto runtime=e.core.capture_runtime().encode(binding,16*1024*1024);
        auto restored=CellEvidence::restore_checkpoint(cp,cp.graph,runtime,binding,16*1024*1024);
        e.wall({0,2});
        require(restored->consume(restored->revision(),{1,"a",e.pose},e.scan,&n10plus_geometry_profile,e.scan.sample_steady_ns).status
                    ==StableFrameStatus::applied,"restored next frame rejected");
        require(restored->persistent_pixels()==e.core.persistent_pixels(),"restored next frame differs");
        // Real through-rays need sustained evidence; a simultaneous surface hit
        // protects its uncertainty region regardless of beam order.
        std::vector<GeometryBeam> crossing{{0,BeamKind::hit,{0,1.365},Point{5,1.365}}};
        require(e.send({},&n10plus_geometry_profile)==StableFrameStatus::applied &&
                e.core.surface_quality({133,45}).confidence == 5,"stable wall decayed without evidence");
        require(e.send(crossing,&n10plus_geometry_profile)==StableFrameStatus::applied,"crossing rejected");
        require(e.core.cell({133,45}).stable && e.core.surface_quality({133,45}).confidence == 4,
                "one crossing must debit exactly once from saturation");
        for(unsigned i=0;i<2;++i)
            require(e.send(crossing,&n10plus_geometry_profile)==StableFrameStatus::applied,"crossing rejected");
        for(unsigned i=0;i<32;++i) {
            auto mixed=crossing;
            mixed.push_back({1,BeamKind::hit,{0,1.365},Point{4.02,1.365}});
            mixed.push_back({2,BeamKind::hit,{0,1.365},Point{4.02,1.365}});
            if(i%2) std::swap(mixed[0].endpoint_odom,mixed[2].endpoint_odom);
            require(e.send(mixed,&n10plus_geometry_profile)==StableFrameStatus::applied,"protected crossing rejected");
            require(e.core.surface_quality({133,45}).confidence == std::min(5u,3+i),
                    "hit must win once independent of order or repeat count");
        }
        require(e.core.cell({133,45}).stable && e.core.surface_quality({133,45}).confidence == 5,
                "same frame hit lost to free");
        for(unsigned i=0;i<4;++i) {
            require(e.send(crossing,&n10plus_geometry_profile)==StableFrameStatus::applied,"sustained crossing rejected");
            require(e.core.cell({133,45}).stable == (i < 3) &&
                    e.core.surface_quality({133,45}).confidence == 4-i, "wrong removal threshold");
        }
        require(!e.core.cell({133,45}).stable,"reliable sustained crossing did not remove wall");
        require(e.core.cell({133,45}).candidate && !e.core.cell({133,45}).measured,
                "residual confidence lost or ordinary free credited early");
        e.wall({0,2},4.012);
        require(!e.core.cell({133,45}).stable,"residual confirmed one hit early");
        e.wall({0,2},4.028);
        require(e.core.cell({133,45}).stable,"same wall failed to rebuild from one point");
        for(unsigned i=0;i<2;++i)
            require(e.send(crossing,&n10plus_geometry_profile)==StableFrameStatus::applied,"second removal rejected");
        for (unsigned i = 0; i < 3; ++i) e.wall({0,2}, 4.125);
        require(e.core.cell({137,45}).stable && !e.core.cell({133,45}).stable,
                "replacement wall reused retired support");
        std::cout<<"static cross-cell, multi-view retention, hit priority, crossing, immutable snapshot, runtime next-frame passed\n";
    } catch(const std::exception& error) {std::cerr<<error.what()<<'\n';return 1;}
}
