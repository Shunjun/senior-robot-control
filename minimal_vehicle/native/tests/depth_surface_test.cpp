#include "depth_image.hpp"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cmath>
#include <iostream>

using namespace minimal_vehicle::depth;
void near(double a,double b) { assert(std::abs(a-b)<1e-8); }

int main() {
    History poses;
    poses.add(10, Pose{});
    poses.add(20, std::nullopt);
    poses.add(30, Pose{});
    poses.add(40, Pose{2,0,0,0,.4});
    assert(!poses.at(15) && !poses.at(20) && !poses.at(25) && !poses.at(41));
    near(poses.at(35)->pitch,.2);
    near(poses.at(35)->x,1);
    poses.add(31,Pose{42});
    near(poses.at(35)->x,1);
    Camera camera{100,100,2,2};
    Pose mount{0,0,2,3.141592653589793,0};
    auto p = Projector(camera,mount,{})(3,1,2);
    near(p.x,.02); near(p.y,.02); near(p.z,0);
    const double half_pi=std::acos(-1.)/2;
    const auto rotated=Projector(camera,{1,0,1,0,half_pi,0},{2,3,0,0,0,half_pi})(2,2,2);
    near(rotated.x,2); near(rotated.y,6); near(rotated.z,1);

    auto plane=decode(camera,mount,{}, {7,208,0,0,0,7,208,7,208,0},2,2,5,true,true);
    assert(plane.size()==3);
    for(auto q:plane) near(q.z,0);
    assert(decode(camera,mount,{}, {0,0},2,1,2,false,true).empty());
    auto metres=decode(camera,mount,{}, {0,0,0,64,0,0,192,127},2,1,8,false,false);
    assert(metres.size()==1);
    near(metres[0].z,0);

    // Samples in gravity axes at a frame-relative height.
    auto strip = [](int start, double jump, double origin) {
        std::vector<Point> points;
        for(int i=start;i<start+20;++i) for(int j=-3;j<=3;++j) {
            double x=(i+.5)*cell;
            points.push_back({x,(j+.5)*cell,.2*std::min(x,12.)+(i>=0?jump:0)-origin});
        }
        return points;
    };
    for(double jump : {.031,.030,-.030,-.6}) {
        Window w;
        assert(w.update(1,0,0,strip(-10,jump,0)));
        auto left=w.at(1,-.015,.015), right=w.at(1,.015,.015);
        assert(left && right);
        near(left->dx,.2); near(right->dx,.2);
        assert(left->edge==(std::abs(jump)>.030) && right->edge==left->edge);
        assert(!w.at(1,.135,.015)->edge);
        assert(!w.at(0,.015,.015));
        assert(!w.delta().empty());
        for(const auto& d:w.delta())
            assert(d.edge==(std::abs(jump)>.030 && std::abs(d.x)<cell));

    }
    // No clean one-sided support across this isolated foreground return.
    Window narrow;
    auto foreground=strip(-10,0,0);
    foreground[10*7+3].z+=.35;
    assert(narrow.update(1,0,0,foreground));
    assert(!narrow.at(1,.015,.015)->fitted);

    constexpr Time second=1000000000;
    Window level;
    const auto flat=strip(400,0,2.4);
    auto rippled=flat;
    rippled.push_back({12.165,.015,.001});
    assert(level.update(second,12,0,rippled,.4));
    const auto ground=level.at(second,12.165,.015);
    assert(ground && !ground->risk && std::isnan(ground->clearance));
    assert(ground->clearance_state==Clearance::unknown);
    auto raised=flat;
    for(auto& q:raised) q.z+=.35;
    assert(level.update(2*second,12,0,raised,.4));
    assert(level.delta().empty());
    near(level.offset(),0);
    auto ambiguous=level.at(2*second,12.165,.015);
    assert(ambiguous && ambiguous->occluded && !ambiguous->fitted && !ambiguous->datum);
    assert(ambiguous->clearance_state==Clearance::unknown);
    assert(level.reference(2*second,12.165,.015)->stamp==second);
    assert(level.update(2*second+1,12,0,raised,.4));
    assert(level.reference(2*second+1,12.165,.015)->stamp==second);
    assert(level.update(3*second,12,0,flat,.4));
    assert(!level.delta().empty());
    assert(!level.update(2*second,12,0,raised,.4));
    assert(!level.delta().empty());

    const auto original=level.reference(3*second,12.165,.015);
    assert(original && original->datum==second && original->stamp==3*second);
    assert(!level.update(5*second,12,0,{}));
    assert(!level.update(4*second,12,0,raised));
    assert(level.update(6*second,12,0,strip(430,0,2.4)));
    auto island=level.reference(6*second,13.065,.015);
    assert(island && island->generation==original->generation && island->datum!=original->datum);
    assert(level.reference(6*second,12.165,.015)->stamp==3*second);
    assert(level.update(7*second,12,0,flat));
    assert(level.reference(7*second,12.165,.015)->datum==original->datum);

    Window w;
    const Time start=1700000000000000000;
    const Time finish=start+42*second/2;
    for(int i=-20;i<=400;i+=10) {
        Time t=start+(i+20)/10*(second/2);
        assert(w.update(t,i*cell,0,strip(i,0,.2*i*cell)));
        auto s=w.at(t,(i+5.5)*cell,.015);
        assert(s && s->fitted && !s->edge && s->datum==start);
        near(s->z,.2*std::min(12.,(i+5.5)*cell)+.12);
        near(s->error,0);
    }
    assert(!w.at(finish,-.015,.015));
    auto rear=w.reference(finish,8.115,.015);
    assert(rear && rear->stamp<finish-second && rear->datum==start);
    near(rear->z,.2*8.115+.12);
    assert(!w.at(finish,8.115,.015));
    assert(!w.reference(finish,-.015,.015));
    auto beam=rippled;
    beam.push_back({12.165,.015,.35});
    beam.push_back({12.165,.015,1.});
    assert(w.update(finish+second/10,12,0,beam,.4));
    auto s=w.at(finish+second/10,12.165,.015);
    near(s->clearance,.35);
    assert(s->risk && !s->edge && s->clearance_state==Clearance::insufficient);
    assert(level.update(8*second,12,0,beam));
    auto unknown=level.at(8*second,12.165,.015);
    assert(unknown && !unknown->risk && unknown->clearance_state==Clearance::unknown);
    near(unknown->clearance,.35);
    assert(!w.at(finish,12.165,.015)->risk);
    assert(!w.update(finish+2*second/10,12,0,{}));
    assert(w.delta().empty());
    assert(w.update(finish+3*second/10,12,0,strip(400,0,2.4)));
    assert(!w.at(finish+3*second/10,12.165,.015)->risk);
    auto hidden=strip(400,0,2.4);
    for(auto& q:hidden) if(std::abs(q.x-12.165)<.001 && std::abs(q.y-.015)<.001) q.z=.35;
    assert(w.update(finish+4*second/10,12,0,hidden,.4));
    auto under=w.at(finish+4*second/10,12.165,.015);
    assert(under && under->risk);
    near(under->clearance,.35);
    assert(w.update(finish+5*second/10,12,0,hidden,.4));
    assert(w.at(finish+5*second/10,12.165,.015)->occluded);
    near(w.at(finish+5*second/10,12.165,.015)->clearance,.35);
    assert(!w.at(finish+5*second/10+live_age_ns,12.165,.015));
    assert(w.reference(finish+2*second,12.165,.015)->stamp==finish+3*second/10);
    auto old=w.generation();
    w.reset();
    assert(w.generation()!=old);
    assert(!w.reference(finish,8.115,.015));
    assert(!w.at(finish+3*second/10,12.165,.015));
    auto gap=strip(-10,-.6,0);
    gap.erase(gap.begin()+9*7,gap.begin()+11*7);
    assert(w.update(1,-.01,0,gap));
    for(auto& d:w.delta()) assert(!d.edge);
    Window negative;
    assert(negative.update(1,-.001,0,{{-5.001,0,0},{4.999,0,0}}));
    assert(negative.at(1,-5.001,0) && negative.at(1,4.999,0));
    assert(negative.update(2,-12,0,strip(-400,0,0)));
    assert(!negative.at(2,4.999,0));
    assert(negative.update(3,-.001,0,strip(-10,0,0)));
    assert(!negative.at(3,4.999,0));
    std::cout<<"depth surface replay passed\n";
}
