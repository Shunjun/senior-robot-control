#include "cell_evidence_fixture.hpp"
#include "sweep_geometry.hpp"
#include <iostream>
#include <algorithm>
#include <fstream>
using namespace minimal_vehicle::native;
using namespace cell_fixture;

namespace {
struct Echo {
    static constexpr int HIT=1, CLEAR=2;
    int packet, group, echo, state, raw_mm;
    double angle=0, time=1, received_at=1, time_uncertainty=0;
};
struct Result {
    int state;
    bool geometry_valid;
    double origin_x, origin_y, endpoint_x, endpoint_y;
    double position_uncertainty, yaw_uncertainty=0, origin_yaw=0;
};
struct Circle {
    struct { std::vector<Echo> beams; } raw;
    std::vector<Result> beams;
};

void compensated_wall() {
    Circle s;
    for (int i=0; i<68; ++i) {
        const auto y=.015+.045*i;
        const auto mm=std::lround(std::hypot(4.005,y)*1000);
        const auto scale=mm*.001/std::hypot(4.005,y);
        s.raw.beams.push_back({i/16,i%16,0,1,int(mm)});
        s.beams.push_back({1,true,0,0,4.005*scale,y*scale,.02});
        s.raw.beams.push_back({i/16,i%16,1,0,0});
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

int main(int argc,char** argv) {
    try {
        compensated_wall();
        if(argc==2) {
            const auto read=[&](const char* suffix) {
                std::ifstream input(std::string(argv[1])+suffix,std::ios::binary);
                if(!input)throw std::runtime_error("legacy fixture missing");
                return std::vector<std::uint8_t>(std::istreambuf_iterator<char>(input),{});
            };
            const auto cp=decode_checkpoint(read(".fixed"));
            const CellRuntimeBinding binding{"map",1,18,std::string(64,'b'),"boot"};
            auto old=CellEvidence::restore_checkpoint(cp,cp.graph,read(".runtime"),binding,16*1024*1024);
            require(!old->cell({133,45}).candidate && !old->cell({133,45}).stable,"old votes became new evidence");
            Episode source;
            for(unsigned i=0;i<21;++i) {
                source.wall({0,0});
                if(i<18)continue;
                require(old->consume(old->revision(),{1,"a",source.pose},source.scan,&n10plus_geometry_profile,
                    source.scan.sample_steady_ns).status==StableFrameStatus::applied,"old runtime continuation rejected");
                require(old->cell({133,45}).stable==(i==20),"old runtime bypassed fresh three-vote rule");
            }
        }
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
        for(unsigned i=0;i<5;++i) require(expired.send({},&n10plus_geometry_profile)==StableFrameStatus::applied,"empty independent scan rejected");
        expired.wall({0,0});expired.wall({0,0});
        require(!expired.core.cell({133,45}).stable,"expired vote survived beyond five independent scans");
        expired.wall({0,0});
        require(expired.core.cell({133,45}).stable,"fresh three votes did not confirm after expiry");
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
        require(e.send(crossing,&n10plus_geometry_profile)==StableFrameStatus::applied,"crossing rejected");
        require(e.core.cell({133,45}).stable,"one crossing removed wall");
        for(unsigned i=0;i<32;++i) {
            auto mixed=crossing;
            mixed.push_back({1,BeamKind::hit,{0,1.365},Point{4.02,1.365}});
            require(e.send(mixed,&n10plus_geometry_profile)==StableFrameStatus::applied,"protected crossing rejected");
        }
        require(e.core.cell({133,45}).stable,"same frame hit lost to free");
        for(unsigned i=0;i<40;++i)
            require(e.send(crossing,&n10plus_geometry_profile)==StableFrameStatus::applied,"sustained crossing rejected");
        require(!e.core.cell({133,45}).stable,"reliable sustained crossing did not remove wall");
        std::cout<<"static cross-cell, multi-view retention, hit priority, crossing, immutable snapshot, runtime next-frame passed\n";
    } catch(const std::exception& error) {std::cerr<<error.what()<<'\n';return 1;}
}
