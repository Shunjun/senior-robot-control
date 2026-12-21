#include "senior_navigation/terrain_navigation.hpp"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <vector>
#include "live_support.hpp"

using namespace senior_navigation::terrain;
struct Frame {
  std::string source = "odom-a";
  uint64_t generation = 0;
  int64_t stamp = 100, datum = 100, previous = 0;
  int origin_x = -167, origin_y = -167;
  std::vector<unsigned> cells;
};

unsigned word(int x, int y, unsigned value) {
  return (x+167) | ((y+167)<<9) | (value<<18);
}

void finite_view() {
  namespace d = minimal_vehicle::depth;
  d::Window w;
  d::EvidenceHistory witnesses;
  d::LiveSupport membership;
  const d::Capability calibrated{.25,.3,.02,.4};
  History frames;
  auto capture = [&](int t, int near, bool risk, bool hole=false) {
    std::vector<d::Point> points;
    for (int i=near; i<40; ++i) for (int j=-14; j<=14; ++j) {
      if (hole && i==6 && j==0) continue;
      double x=(i+.5)*cell, y=(j+.5)*cell;
      points.push_back({x,y,0});
      points.push_back({x,y,(risk && i==14 && j==0) ? .2 : .6});
    }
    assert(w.update(t,0,0,points,.4));
    Frame live,stable;
    d::observe_frame(w,witnesses,t-1,"odom",calibrated,live,stable);
    // Finite forward patch. Place the optical edge between sampled
    // centres, just beyond the far edge of the preceding cell.
    const d::Pose mount{near*cell+.0001,0,1,std::acos(-1.),0,0};
    const d::Camera intrinsics{1/cell,1/cell,-.5,14};
    membership.annotate(w,calibrated,live,
        d::OutsideImage{d::Projector(intrinsics,mount,{}),double(40-near),29});
    assert(frames.offer(live,t));
    auto view=frames.at(t);
    if (t==2) assert(view->state(6,0)==7);
    if (t==3) assert(view->state(6,0)==8);
    if (t==4) assert(view->state(14,0)==6);
    return stopping({}, {.5,0}, {.2,.15}, {.5,1.,.25}, [&](Pose p) {
      return supported(*view,{},p,{.2,.15});
    });
  };
  assert(!capture(1,12,false));  // no evidence at the front bumper
  assert(capture(2,4,false));    // x=6 is inside a proven disk, not its centre
  assert(capture(3,12,false));   // previous support in the near blind strip
  assert(!capture(4,12,true));   // new low obstacle in the braking extension
  assert(!frames.at(4+age));     // history cannot renew a dead stream
  assert(capture(5,4,false));
  assert(!capture(6,4,false,true));  // visible hole invalidates old support
  assert(!capture(7,12,false));      // the invalidated support cannot come back
  assert(capture(8,4,false));
  w.reset();
  assert(!capture(9,12,false));  // the old blind strip cannot cross epochs
}

struct Grid {
  double getResolution() const {return .03;}
  double getOriginX() const {return 0.;}
  double getOriginY() const {return 0.;}
  unsigned getSizeInCellsX() const {return 10;}
  unsigned getSizeInCellsY() const {return 10;}
  void mapToWorld(unsigned x,unsigned y,double& u,double& v) const {
    u=(x+.5)*cell; v=(y+.5)*cell;
  }
};

int main() {
  // Local centre is in source cell 0. Its rotated corner still reaches cell 1.
  assert(intersecting(Grid{},Box({.025,.025,.785},{.025,.025}),
      [](unsigned x,unsigned y,double,double){return x==1 && y==0;}));
  finite_view();
  assert(std::abs(yaw_delta(3.14,-3.14)) < .004);
  History epoch;
  Frame depth;
  assert(epoch.offer(depth,100));
  assert(epoch.select("odom-a",1,125));
  assert(!epoch.at(125));
  depth.stamp=130;
  assert(!epoch.offer(depth,130));
  depth.generation=1;
  assert(epoch.offer(depth,130));
  assert(!epoch.select("odom-a",0,140));
  assert(epoch.select("odom-b",0,150));
  assert(!epoch.offer(depth,160));
  assert(!epoch.select("odom-a",2,180));
  History frames;
  Frame f;
  f.cells = {word(14, 0, 3)};
  assert(frames.offer(f, 100));
  Overlay overlay;
  const auto blocked = [&](int64_t now, bool lidar, bool stable) {
    Snapshot cycle{frames.at(now),now,{}};
    if (lidar) {cycle.hits.push_back({.435,.015});}
    overlay.edges.clear();
    if (cycle.depth && cycle.depth->risk(14,0)) {overlay.edges.push_back({.435,.015});}
    const bool retire = std::isfinite(overlay.rendered.left);
    Bounds dirty;
    overlay.replace(std::move(cycle),cell,&dirty.left,&dirty.bottom,&dirty.right,&dirty.top);
    if (retire) {assert(dirty.left < .435 && dirty.right > .435);}
    bool lethal = stable;  // master after StaticLayer
    overlay.paint(now,[&](Point){lethal=true;});
    return lethal;
  };
  assert(blocked(150, false, false));
  assert(!blocked(100+age, false, false));
  assert(blocked(100+age, true, false));
  assert(blocked(100+age, false, true));
  f.stamp += age;
  f.generation++;
  assert(frames.offer(f, f.stamp));
  assert(blocked(f.stamp, false, false));
  const auto old = f;
  f.cells.clear();
  f.stamp++;
  assert(frames.offer(f, f.stamp));
  assert(!frames.offer(old, f.stamp));
  assert(!blocked(f.stamp, false, false));
  assert(blocked(f.stamp, false, true));
  f.stamp++;
  f.source = "odom-b";
  f.generation = 0;
  for (int x=-30; x<30; ++x)
    for (int y=-15; y<15; ++y)
      f.cells.push_back(word(x, y, x==14 && y==0 ? 6 : 1));
  assert(frames.offer(f, f.stamp));
  auto view = frames.at(f.stamp);
  const Body body{.2, .15};
  const Braking brake{.5, 1., .25};
  const auto clear = [&](double v) {
    return stopping({}, {v,0}, body, brake, [&](Pose p) {
      return supported(*view, {}, p, body);
    });
  };
  // Leading edge reaches .325 after hold, .575 after braking.
  assert(!clear(.5));
  assert(clear(-.5));
  assert(clear(.2));
  // An occluded cell straddles the front face. Even a sub-cell approach
  // enters it, but backing away does not require seeing through the chassis.
  for (unsigned code : {4u, 5u, 6u}) {
    f.cells.push_back(word(6,0,code));
    f.stamp++;
    assert(frames.offer(f,f.stamp));
    view=frames.at(f.stamp);
    assert(!clear(.01));
    assert(clear(-.01));
    f.cells.pop_back();
  }
  f.stamp++;
  f.cells.back() = word(14,0,1);
  assert(frames.offer(f,f.stamp));
  assert(frames.at(f.stamp)->risk(14,0));
}
