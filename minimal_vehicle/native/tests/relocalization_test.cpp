#include "relocalization.hpp"
#include "relocalization_index.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
using namespace minimal_vehicle::relocalization;
constexpr double pi = 3.14159265358979323846;
Map fixture(bool repeated = false) {
    Map m{100, 80, 0.2, -4, -3, std::vector<Cell>(8000, Cell::Unknown)};
    for (auto p : std::vector<Point>{{1,1},{2,1},{1,3},{4,2},{3,4},{5,3},{2,5},{5,5}}) {
        auto mark = [&](double x) { m.cells[int((p.y-m.origin_y)/m.resolution)*m.width + int((x-m.origin_x)/m.resolution)] = Cell::StableObstacle; };
        mark(p.x);
        if (repeated) mark(p.x + 7);
    }
    return m;
}
Frame frame(unsigned id, Pose pose) {
    Frame f{id, double(id), pose, {}};
    for (auto p : std::vector<Point>{{1.1,1.1},{2.1,1.1},{1.1,3.1},{4.1,2.1},{3.1,4.1},{5.1,3.1},{2.1,5.1},{5.1,5.1}}) {
        double x=p.x-pose.x, y=p.y-pose.y;
        f.hits.push_back({cos(pose.yaw)*x+sin(pose.yaw)*y,-sin(pose.yaw)*x+cos(pose.yaw)*y});
    }
    return f;
}
void check_full_evidence(const Map &map,const std::vector<Frame> &history,const Result &result) {
    auto index=StableIndex::build(map,"evidence-oracle");
    const auto current=history.back().odom;size_t support=0,total=0;double squared=0;
    for(const auto &f:history) for(auto p:f.hits) {
        double wx=f.odom.x+cos(f.odom.yaw)*p.x-sin(f.odom.yaw)*p.y-current.x;
        double wy=f.odom.y+sin(f.odom.yaw)*p.x+cos(f.odom.yaw)*p.y-current.y;
        double bx=cos(current.yaw)*wx+sin(current.yaw)*wy;
        double by=-sin(current.yaw)*wx+cos(current.yaw)*wy;
        Point q{result.candidate.x+cos(result.candidate.yaw)*bx-sin(result.candidate.yaw)*by,
                result.candidate.y+sin(result.candidate.yaw)*bx+cos(result.candidate.yaw)*by};
        auto nearest=index->nearest(q,.8*map.resolution);++total;
        if(nearest) {++support;squared+=std::pow(q.x-nearest->x,2)+std::pow(q.y-nearest->y,2);}
    }
    assert(result.support==support);
    assert(std::abs(result.score-double(support)/total)<1e-12);
    assert(std::abs(result.residual-std::sqrt(squared/support))<1e-12);
}
int main() {
    auto original_map=fixture();
    auto index=StableIndex::build(original_map,"fixture-v1");
    assert(index->updated(original_map,"fixture-v1")==index);
    // The first obstacle at (25,20) shares a coarse tile with this empty box.
    assert(!index->upper(16,16,24,24));
    assert(index->upper(16,16,25,24));
    assert(!index->upper(-90,-10,-1,80));
    Map changed_map=original_map;
    changed_map.cells[10*changed_map.width+10]=Cell::StableObstacle;
    for(size_t i=0;i<original_map.cells.size();++i)
        if(original_map.cells[i]==Cell::StableObstacle) {changed_map.cells[i]=Cell::Unknown;break;}
    auto updated=index->updated(changed_map,"fixture-v1");
    assert(updated!=index);
    auto rebuilt=StableIndex::build(changed_map,"fixture-v1");
    for(int y=0;y<changed_map.height;++y) for(int x=0;x<changed_map.width;++x) {
        Point p{changed_map.origin_x+(x+.37)*changed_map.resolution,
                changed_map.origin_y+(y+.61)*changed_map.resolution};
        auto a=updated->nearest(p,.3),b=rebuilt->nearest(p,.3);
        assert(bool(a)==bool(b));
        if(a) assert(std::abs(std::hypot(a->x-p.x,a->y-p.y)-std::hypot(b->x-p.x,b->y-p.y))<1e-12);
        double expected=.3;
        for(int qy=0;qy<changed_map.height;++qy) for(int qx=0;qx<changed_map.width;++qx)
            if(changed_map.cells[qy*changed_map.width+qx]==Cell::StableObstacle)
                expected=std::min(expected,std::hypot(changed_map.origin_x+(qx+.5)*changed_map.resolution-p.x,
                    changed_map.origin_y+(qy+.5)*changed_map.resolution-p.y));
        assert(std::abs((a?std::hypot(a->x-p.x,a->y-p.y):.3)-expected)<1e-12);
        assert(updated->truncated_distance(x,y)==rebuilt->truncated_distance(x,y));
        assert(updated->upper(x,y,x+3,y+4)==rebuilt->upper(x,y,x+3,y+4));
        bool occupied=false;
        for(int v=std::max(0,y-5);v<=std::min(y+9,changed_map.height-1);++v)
            for(int u=std::max(0,x-7);u<=std::min(x+6,changed_map.width-1);++u)
                occupied|=changed_map.cells[v*changed_map.width+u]==Cell::StableObstacle;
        assert(bool(updated->upper(x-7,y-5,x+6,y+9))==occupied);
    }
    assert(index->map().cells==original_map.cells);
    assert(index->updated(original_map,"fixture-v2")!=index);
    Map shifted=original_map;shifted.origin_x+=.03;
    assert(index->updated(shifted,"fixture-v1")->map().origin_x==shifted.origin_x);
    Config config;
    config.min_support=6; // Eight-landmark synthetic fixture; production default is 24.
    config.yaw_bins=128;
    config.max_nodes=2000000;
    Matcher reused(index,config);
    assert(reused.add(frame(1,{3,3,pi})).status==Status::Confirming);
    Map fine=fixture();
    fine.resolution=0.03; fine.width=667; fine.height=534;
    fine.cells.assign(size_t(fine.width)*fine.height,Cell::Unknown);
    auto original=frame(1,{0,0,0});
    for(auto p:original.hits) {
        int x=int((p.x-fine.origin_x)/fine.resolution), y=int((p.y-fine.origin_y)/fine.resolution);
        fine.cells[y*fine.width+x]=Cell::StableObstacle;
    }
    auto fine_index=StableIndex::build(fine,"fine-v1");Map fine_change=fine;
    fine_change.cells[100*fine.width+100]=Cell::StableObstacle;
    for(size_t i=0;i<fine.cells.size();++i) if(fine.cells[i]==Cell::StableObstacle) {
        fine_change.cells[i]=Cell::Unknown;break;
    }
    auto fine_updated=fine_index->updated(fine_change,"fine-v1");
    auto fine_rebuilt=StableIndex::build(fine_change,"fine-v1");
    for(int y=0;y<fine.height;++y) for(int x=0;x<fine.width;++x)
        assert(fine_updated->truncated_distance(x,y)==fine_rebuilt->truncated_distance(x,y));
    Pose truth{3.137,3.079,pi-0.024};
    // One of eight stored obstacles has moved. Its scan endpoint is an outlier.
    auto changed=frame(1,truth);changed.hits.back().x+=0.8;
    Matcher global(fine, config,{},Pose{-2,-1,0});
    auto a=global.add(changed);
    std::cout << "fine initial status=" << int(a.status) << " error=" << std::hypot(a.candidate.x-truth.x,a.candidate.y-truth.y) << std::endl;
    assert(a.status==Status::Confirming);
    assert(std::hypot(a.candidate.x-truth.x,a.candidate.y-truth.y)<0.03);
    assert(std::abs(std::remainder(a.candidate.yaw-truth.yaw,2*pi))<0.006);
    std::cout << "fine yaw_error=" << std::abs(std::remainder(a.candidate.yaw-truth.yaw,2*pi))
              << " rms=" << a.residual << " nodes=" << a.nodes
              << " support=" << a.support << " separation=" << a.separation << std::endl;
    auto duplicate=global.add(frame(1,truth));
    assert(duplicate.frames==1);
    truth.x+=0.2;
    auto second=frame(2,truth);second.hits.back().x+=0.8;
    assert(global.add(second).status==Status::Confirming);
    truth.x+=0.2;
    auto third=frame(3,truth);third.hits.back().x+=0.8;
    auto confirmed=global.add(third);
    assert(confirmed.status==Status::Confirmed && confirmed.frames==3);
    check_full_evidence(fine,{changed,second,third},confirmed);
    assert(confirmed.nodes<a.nodes);
    // A changing optimum must not inherit old evidence from another pose.
    Matcher moving(fine,config);
    auto noisy=second;
    for(auto &p:noisy.hits) p.x+=.009;
    auto initial=moving.add(changed);
    auto shifted_fit=moving.add(noisy);
    assert(shifted_fit.status==Status::Confirming);
    assert(std::abs(shifted_fit.candidate.x-initial.candidate.x-.2)>1e-5);
    check_full_evidence(fine,{changed,noisy},shifted_fit);
    auto final_fit=moving.add(third);
    assert(final_fit.status==Status::Confirmed);
    check_full_evidence(fine,{changed,noisy,third},final_fit);
    Matcher corridor(fixture(true),config,{},Pose{3,3,pi});
    assert(corridor.add(frame(1,{3,3,pi})).status==Status::Ambiguous);
    auto rival= corridor.add(frame(2,{3.2,3,pi}));
    assert(rival.status==Status::Ambiguous && rival.frames==2);
    assert(corridor.add(frame(3,{3.4,3,pi})).status==Status::Ambiguous);
    // The first scan fits both rooms. New visibility reveals landmarks only
    // in the distant room. The prior must not have evicted that hypothesis.
    auto rooms=fixture(true);
    for(int i=0;i<5;++i)
        rooms.cells[45*rooms.width+60+5*i]=Cell::StableObstacle;
    Matcher relocated(rooms,config,{},Pose{3,3,pi});
    assert(relocated.add(frame(1,{3,3,pi})).status==Status::Ambiguous);
    for(unsigned id=2;id<=3;++id) {
        const double x=3+.2*(id-1);
        auto observation=frame(id,{x,3,pi});
        for(int i=0;i<5;++i) observation.hits.push_back({x-1.1-i,-3.1});
        auto found=relocated.add(observation);
        assert(found.status==(id==3?Status::Confirmed:Status::Confirming));
        assert(std::abs(found.candidate.x-x-7)<.01);
    }
    Matcher local(fixture(true),config,Seed{{3,3,pi},0.5,0.15});
    auto l=local.add(frame(1,{3,3,pi})); std::cout << "local status=" << int(l.status) << " score=" << l.score << " sep=" << l.separation << " nodes=" << l.nodes << std::endl; assert(l.status==Status::Confirming);
    assert(local.add(frame(2,{3.2,3,pi})).status==Status::Confirming);
    assert(local.add(frame(3,{3.4,3,pi})).status==Status::Confirmed);
    Config limited=config; limited.max_nodes=1;
    Matcher budget(fixture(),limited);
    assert(budget.add(frame(1,{3,3,pi})).status==Status::BudgetExceeded);
    Matcher cancelled(fixture(),config);
    assert(cancelled.add(frame(1,{3,3,pi}), []{return true;}).status==Status::Cancelled);
    unsigned polls=0;
    Matcher late_cancel(fixture(),config);
    assert(late_cancel.add(frame(1,{3,3,pi}), [&]{return ++polls>150;}).status==Status::Cancelled);
    // One local root and one leaf, then cancellation during ICP. A transient
    // request must survive subsequent callback polls and discard the attempt.
    Matcher pulse(fixture(),config,Seed{{3,3,pi},.001,.001});
    unsigned calls=0;
    auto stopped=pulse.add(frame(1,{3,3,pi}),[&]{return ++calls==3;});
    assert(stopped.status==Status::Cancelled);
    assert(pulse.add(frame(2,{3,3,pi})).frames==1);
    Map unknown=fixture();
    for(auto &c: unknown.cells) c=Cell::InferredFree;
    Matcher no_obstacles(unknown,config);
    assert(no_obstacles.add(frame(1,{3,3,pi})).status==Status::NoMatch);
    Matcher conflict(fixture(),config);
    assert(conflict.add(frame(1,{3,3,pi})).status==Status::Confirming);
    auto wrong=frame(2,{3,3,pi});
    for(auto &p:wrong.hits) p.x+=2.3;
    assert(conflict.add(wrong).status!=Status::Confirmed);
    assert(conflict.add(frame(3,{3,3,pi})).frames==1);
    Matcher outside(fixture(),config,Seed{{100,100,0},0.1,0.1});
    assert(outside.add(frame(1,{3,3,pi})).status==Status::NoMatch);
    std::cout << "relocalization: four scenarios and guards passed\n";
}
