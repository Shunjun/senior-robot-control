// Offline ROS-shaped input to the same decoder, geometry and mapping owner.
#include "terrain_record.hpp"
#include "depth_image.hpp"
#include "cell_evidence_fixture.hpp"
#include <iostream>
using namespace minimal_vehicle;
using namespace minimal_vehicle::native;
using cell_fixture::require;

namespace {
struct Capture {
    std::string source;
    std::uint64_t generation{};
    depth::Time stamp{},previous{},datum{};
    int origin_x{},origin_y{};
    std::vector<unsigned> cells;
};
struct Raw : lslidar_driver::deskew::Beam {
    enum {HIT=1,CLEAR=2};
    int state=HIT;
};
struct Beam {
    int state=1;
    bool geometry_valid=true;
    double origin_x{},origin_y{},origin_yaw{},endpoint_x{},endpoint_y{},position_uncertainty{},yaw_uncertainty{};
};
struct Use {
    bool selected=true,body_return=false,match=true,hit=true,ground=false,obstacle=true;
    bool lidar_only=true,attitude=false;
    double free_m{},revoke_m{};
    std::int64_t stamp{},datum{};
    std::uint64_t generation{};
};
struct Record {
    struct {
        int algorithm_version=2;
        std::string prediction_source="odom";
        struct { double end_time{}; std::vector<Raw> beams; } raw;
        std::vector<Beam> beams;
        struct {
            float angle_min=-M_PI,angle_increment=2*M_PI/540,range_max=100;
            std::vector<float> ranges=std::vector<float>(540,NAN);
        } projection;
    } sweep;
    std::uint64_t generation{};
    std::vector<Use> decisions;
    std::vector<Capture> depth;
};
Point identity(double x,double y) { return {x,y}; }
Record wall(int frame) {
    Record record;
    auto& s=record.sweep;
    s.raw.end_time=frame*.1;
    auto& scan=s.projection;
    const double origin=frame>18?2.:0.;
    for (int i=0;i<68;++i) {
        Raw r;
        r.time=r.received_at=s.raw.end_time;
        r.packet=i+1;
        r.angle=std::atan2(.015+.045*i-origin,4.005);
        r.raw_mm=std::lround(1000*std::hypot(4.005,.015+.045*i-origin));
        s.raw.beams.push_back(r);
        const double range=r.raw_mm*.001;
        Beam beam;
        beam.origin_y=origin;
        beam.endpoint_x=range*std::cos(r.angle);
        beam.endpoint_y=origin+range*std::sin(r.angle);
        s.beams.push_back(beam);
        auto& d=record.decisions.emplace_back();
        d.free_m=d.revoke_m=std::hypot(beam.endpoint_x,beam.endpoint_y-origin);
        const double angle=std::atan2(beam.endpoint_y,beam.endpoint_x);
        auto& bin=scan.ranges[std::lround((angle-scan.angle_min)/scan.angle_increment)%540];
        bin=std::fmin(bin,float(std::hypot(beam.endpoint_x,beam.endpoint_y)));
    }
    return record;
}
std::vector<std::uint8_t> digest_input(const CellEvidence& owner) {
    auto cp=owner.capture_checkpoint();
    cp.cut_revision=0;
    return encode_checkpoint(cp);
}
}

const depth::Capability calibrated{.03,.3,.02,.4}; // synthetic test only

unsigned at(const Capture& f,int x,int y) {
    for (auto word:f.cells)
        if (int(word&511)+f.origin_x==x && int((word>>9)&511)+f.origin_y==y) return word>>18;
    return 0;
}

void check_open() {
    const depth::Camera camera{100,100,32,32};
    const depth::Pose mount{0,0,2,M_PI,0};
    const depth::Projector project(camera,mount,{});
    std::vector<std::uint8_t> pixels;
    for (int i=0;i<65*65;++i) pixels.insert(pixels.end(),{7,208});
    const auto plane=depth::decode(camera,mount,{},pixels,65,65,130,true,true);
    const depth::RayImage rays(project,65,65,plane);
    const auto foot=project(52,32,2);
    require(rays.clears(foot,.4) && !rays.clears(project(62,32,2),.4),"height FOV");
    require(!rays.clears(project(32,32,2),.4),"one ground pixel proves clearance");
    for (int value:{0,1500}) {
        auto changed=plane;
        changed[32*65+55]=project(55,32,value*.001);
        require(!depth::RayImage(project,65,65,changed).clears(foot,.4),"hole or obstruction");
    }
    depth::Window w;
    depth::EvidenceHistory history;
    for (int i=1;i<=3;++i) {
        require(w.update(i,0,0,plane,.4,i==1?nullptr:&rays),"plane input");
        Capture live,stable;
        depth::observe_frame(w,history,i-1,"odom",calibrated,live,stable);
        require(at(live,12,0)==(i==1?4u:1u),"plane clearance");
        require(at(stable,12,0)==(i==3?1u:0u),"support confirmation");
    }
}

enum class Scene { grade, edge, low, level };
std::vector<depth::Point> patch(Scene scene) {
    std::vector<depth::Point> points;
    for (int i=-10;i<10;++i) for (int j=-5;j<=5;++j) {
        const auto x=(i+.5)*depth::cell,y=(j+.5)*depth::cell;
        double z=0;
        if (scene==Scene::grade) z=.4*std::max(0.,x);
        if (scene==Scene::edge && i>=0) z=.06;
        points.push_back({x,y,z});
        points.push_back({x,y,z+(scene==Scene::low && i==4?.3:.6)});
    }
    return points;
}

unsigned saved(const CellEvidence& owner,int x) {
    const auto cp=owner.capture_checkpoint();
    const auto lo=cp.extent.lower;
    return cp.packed_cells.at((0-lo.y)*(cp.extent.upper.x-lo.x)+x-lo.x)>>4;
}

void check_change(Scene scene) {
    const bool edge=scene==Scene::edge;
    const int x=edge?0:4;
    const unsigned hazard=edge?3:2;
    depth::Window w;
    depth::EvidenceHistory history;
    std::vector<Capture> sealed;
    for (int i=1;i<=5;++i) {
        const auto previous=w.last_stamp();
        require(w.update(i,.03*i,0,patch(i<=3?scene:Scene::level),.4),"capture");
        Capture live,stable;
        depth::observe_frame(w,history,previous,"odom",calibrated,live,stable);
        if (i<=3) require(at(live,x,0)==(edge?3u:6u),"live hazard missed");
        require(at(stable,x,0)==(i==3?hazard:i==5?1u:0u),"wrong persistence");
        if (edge && i==3) require(at(stable,-5,0)==1,"lower floor blocked");
        if (!stable.cells.empty()) sealed.push_back(stable);
    }
    w.reset();
    cell_fixture::Episode e;
    std::unique_ptr<CellEvidence> resumed;
    for (int i=1;i<=26;++i) {
        auto r=wall(i);
        for (const auto& f:sealed)
            if ((i==23 && f.stamp<=3) || (i==25 && f.stamp==4) || (i==26 && f.stamp==5))
                r.depth.push_back(f);
        validate_terrain(r);
        e.scan.depth=depth::decode_frames(r,i*100000000LL,identity);
        require(e.send(terrain_view(r,identity,false),&n10plus_geometry_profile)==StableFrameStatus::applied,
                "terrain write");
        if (i>=23) require(saved(e.core,x)==(i==26?1:hazard),"missing or premature retirement");
        if (i==23) {
            const CellRuntimeBinding binding{"map",1,23,std::string(64,'a'),"boot"};
            auto cp=decode_checkpoint(encode_checkpoint(e.core.capture_checkpoint()));
            resumed=CellEvidence::restore_checkpoint(cp,e.graph,
                e.core.capture_runtime().encode(binding,32<<20),binding,32<<20);
        } else if (resumed) {
            require(resumed->consume(resumed->revision(),{1,"a",e.pose},e.scan,&n10plus_geometry_profile,
                e.scan.sample_steady_ns).status==StableFrameStatus::applied,"resume tail");
        }
        if (resumed) require(digest_input(e.core)==digest_input(*resumed),"restored terrain diverged");
    }
    require(resumed->cell({133,45}).stable,"wall changed");
    cell_fixture::Episode batch;
    auto record=wall(1);
    record.depth=sealed;
    validate_terrain(record);
    const auto through=depth::advance_watermark(record,0,0);
    require(through==5,"capture watermark");
    auto stale=record;
    ++stale.generation;
    for (auto& f:stale.depth) ++f.generation;
    for (auto& d:stale.decisions) ++d.generation;
    validate_terrain(stale);
    try { depth::advance_watermark(stale,0,through); throw std::runtime_error("old packet accepted"); }
    catch (const std::invalid_argument&) {}
    try { depth::advance_watermark(record,1,0); throw std::runtime_error("retired generation accepted"); }
    catch (const std::invalid_argument&) {}
    batch.scan.depth=depth::decode_frames(record,100000000LL,identity);
    batch.wall({0,0});
    require(saved(batch.core,x)==1,"same sweep lost later evidence");
    batch.scan.depth=std::vector<DepthCell>{{{.015,.015},3,6},{{.015,.015},1,6},{{.015,.015},0,7}};
    batch.wall({0,0});
    require(saved(batch.core,0)==3,"collision or unknown erased hazard");
    record.depth.back().cells.push_back(6u<<18);
    try { validate_terrain(record); throw std::runtime_error("live risk decoded"); }
    catch (const std::invalid_argument&) {}
}

void check_low_views() {
    // The whole measured floor is under a low roof. No clear neighbour
    // supplies the datum, and repeated images from one view cannot certify it.
    depth::Window w;
    depth::EvidenceHistory history;
    auto points=patch(Scene::level);
    for (auto& p:points) if (p.z>0) p.z=.3;
    for (int i=1;i<=4;++i) {
        require(w.update(i,i==4?.06:0,0,points,.4),"low scene");
        Capture live,stable;
        depth::observe_frame(w,history,i-1,"odom",calibrated,live,stable);
        require(at(live,4,0)==6 && at(stable,4,0)==(i==4?2u:0u),"low view identity");
    }
}

void check_pause() {
    depth::Window w;
    depth::EvidenceHistory history;
    for (int i=1;i<=5;++i) {
        const bool present=i==2 || i==3;
        const auto points=patch(present?Scene::low:Scene::level);
        require(w.update(i,.04*i,0,points,.4),"paused return");
        Capture live,stable;
        depth::observe_frame(w,history,i-1,"odom",calibrated,live,stable);
        if (present) require(at(live,4,0)==6,"paused risk lost");
        require(at(stable,4,0)==(i==5?1u:0u),"short pause persisted");
    }
}

void check_motion_and_capability() {
    depth::Window w;
    depth::EvidenceHistory plain,configured;
    Capture verified;
    for (int frame=1;frame<=2;++frame) {
        std::vector<depth::Point> points;
        for (int i=-9;i<=9;++i) for (int j=-5;j<=5;++j) {
            const auto x=(i+.5)*depth::cell, y=(j+.5)*depth::cell;
            const double z=i<0?0:-.05-frame*.01;
            points.push_back({x,y,z});
            points.push_back({x,y,z+.6});
        }
        require(w.update(frame,0,0,points,.4),"valid moving surface");
        Capture current,stable,measured;
        verified={};
        depth::observe_frame(w,plain,frame-1,"odom",{},current,stable);
        depth::observe_frame(w,configured,frame-1,"odom",calibrated,measured,verified);
        require(stable.cells.empty(),"moving face persisted or uncalibrated surface released");
    }
    require(!verified.cells.empty(),"calibrated support ignored");
    for (auto word:verified.cells) require((word>>18)==1,"moving edge entered archive");
}

int main() {
    check_open();
    check_pause();
    check_low_views();
    check_motion_and_capability();
    for (auto scene:{Scene::grade,Scene::edge,Scene::low}) check_change(scene);
    cell_fixture::Episode e;
    std::unique_ptr<CellEvidence> resumed;
    depth::Window window;
    depth::EvidenceHistory history;
    std::vector<depth::Point> step;
    for (int i=-10;i<10;++i) for (int j=-3;j<=3;++j) {
        const auto x=(i+.5)*depth::cell;
        step.push_back({x,(j+.5)*depth::cell,.2*x+(i>=0?-.031:0)});
    }
    for (int i=1;i<=26;++i) {
        auto record=wall(i);
        if (i==24) {
            for (int k=1;k<=4;++k) {
                const auto t=2300000000LL+k*20000000;
                const auto previous=window.last_stamp();
                require(window.update(t,k*.03,0,step),"valid depth");
                Capture live,stable;
                depth::observe_frame(window,history,previous,"odom",{},live,stable);
                require(!live.cells.empty() && stable.cells.empty()==(k<3),"candidate promotion");
                for (auto word:stable.cells) require((word>>18)==3,"fabricated passability");
                if (k>2) record.depth.push_back(stable);
                require(!window.update(t,k*.03,0,step),"duplicate counted");
            }
            window.reset();
            require(record.depth.size()==2,"missed inter-sweep frame");
            auto bad=record;
            bad.depth[1]=bad.depth[0];
            try { validate_terrain(bad); throw std::runtime_error("duplicate accepted"); }
            catch (const std::invalid_argument&) {}
            bad=record;
            bad.depth[1].generation++;
            try { validate_terrain(bad); throw std::runtime_error("generation accepted"); }
            catch (const std::invalid_argument&) {}
            bad=record;
            bad.sweep.projection.ranges[0]=1;
            try { validate_terrain(bad); throw std::runtime_error("synthetic match accepted"); }
            catch (const std::invalid_argument&) {}
        }
        validate_terrain(record);
        auto matches=terrain_view(record,identity,true);
        require(matches.size()==68 && std::all_of(matches.begin(),matches.end(),
            [](auto& beam){return beam.kind==BeamKind::hit;}),"non-lidar match");
        auto write=terrain_view(record,identity,false);
        e.scan.depth=depth::decode_frames(record,i*100000000LL,identity);
        for (const auto& cell:*e.scan.depth) require(std::abs(cell.odom.x)<.03,"back filled");
        require(e.send(write,&n10plus_geometry_profile)==StableFrameStatus::applied,"live write");
        if (resumed) {
            require(resumed->consume(resumed->revision(),{1,"a",e.pose},e.scan,&n10plus_geometry_profile,
                e.scan.sample_steady_ns).status==StableFrameStatus::applied,"tail write");
            require(digest_input(e.core)==digest_input(*resumed),"tail mismatch");
        }
        if (i==23 || i==24) {
            const CellRuntimeBinding binding{"map",1,std::uint64_t(i),std::string(64,'a'),"boot"};
            auto cp=decode_checkpoint(encode_checkpoint(e.core.capture_checkpoint()));
            resumed=CellEvidence::restore_checkpoint(cp,e.graph,
                e.core.capture_runtime().encode(binding,32<<20),binding,32<<20);
            require(digest_input(e.core)==digest_input(*resumed),"resume mismatch");
        }
    }
    auto layer=resumed->depth_pixels().value();
    require(std::count(layer.begin(),layer.end(),3)==14,"two faces only");
    require(resumed->cell({133,45}).stable,"true wall lost");
    e.graph.anchors.at("a").translation.x=.3;
    e.graph.sequence++;
    e.graph.anchor_digest=std::string(64,'c');
    require(resumed->apply_graph(resumed->revision(),e.graph),"graph change");
    layer=*resumed->depth_pixels();
    require(std::count(layer.begin(),layer.end(),3)==0 && resumed->cell({143,45}).stable,"wrong anchor");
    std::cout<<"open, grade, low and edge change OK; 26 sweeps, 4 depth frames, 2 sealed cuts, 14 edge cells; tail and anchor OK\n";
}
