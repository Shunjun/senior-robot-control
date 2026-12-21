#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <limits>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

namespace senior_navigation::terrain
{
// TerrainFrame wire geometry and depth_surface::live_age_ns. The lidar
// ingress hard age is also one second, always from its own capture.
constexpr int64_t age = 1000000000;
constexpr double cell = .03;
constexpr int width = 335;

inline bool fresh(int64_t stamp, int64_t now)
{
  return stamp > 0 && stamp <= now && now - stamp < age;
}

inline bool support(unsigned code)
{
  return code == 1 || code == 7 || code == 8;
}

struct View
{
  std::string source;
  uint64_t generation;
  int64_t datum;
  int64_t stamp, x, y;
  std::unordered_map<unsigned, unsigned> cells;

  unsigned state(int64_t i, int64_t j) const
  {
    i -= x;
    j -= y;
    if (i < 0 || j < 0 || i >= width || j >= width) {return 0;}
    const auto it = cells.find(i | (j << 9));
    return it == cells.end() ? 0 : it->second;
  }

  bool risk(int64_t i, int64_t j) const
  {
    const auto code = state(i, j);
    return code == 3 || code == 6;
  }
};

inline double yaw_delta(double from, double to)
{
  return std::atan2(std::sin(to-from),std::cos(to-from));
}

class History
{
public:
  // One odom epoch, two independent capture watermarks. No interpolation
  // between boot IDs, even when a delayed writer has a newer ROS stamp.
  bool select(const std::string & source, uint64_t generation, int64_t stamp)
  {
    if (source.empty() || retired_.count(source)) {return false;}
    if (source != source_) {
      if (stamp < newest_) {return false;}
      if (!source_.empty()) {retired_.insert(source_);}
      source_ = source;
    } else if (generation == generation_) {
      newest_ = std::max(newest_,stamp);
      return true;
    } else if (generation < generation_) {return false;}
    generation_ = generation;
    newest_ = stamp;
    view_.reset();
    stamp_ = 0;
    return true;
  }

  bool matches(const std::string & source, uint64_t generation) const
  {
    return source == source_ && generation == generation_;
  }

  template<class Frame>
  bool offer(const Frame & f, int64_t now)
  {
    if (!fresh(f.stamp, now) || (matches(f.source,f.generation) && f.stamp <= stamp_) ||
      retired_.count(f.source) || (source_ == f.source && f.generation < generation_) ||
      f.datum < 0 || f.datum > f.stamp || f.previous < 0 || f.previous >= f.stamp)
    {
      return false;
    }
    auto next = std::make_shared<View>();
    next->source = f.source;
    next->generation = f.generation;
    next->datum = f.datum;
    next->stamp = f.stamp;
    next->x = f.origin_x;
    next->y = f.origin_y;
    next->cells.reserve(f.cells.size());
    bool observed = false;
    for (auto word : f.cells) {
      const unsigned code = word >> 18;
      if ((word & 511) >= width || ((word >> 9) & 511) >= width ||
        !(code == 1 || (code >= 3 && code <= 8))) {return false;}
      observed |= code != 8;
      auto & slot = next->cells[word & ((1 << 18) - 1)];
      // A missing vertical datum cannot certify support. Keep immediate risks.
      if (slot == 3 || slot == 6) {continue;}
      if (code == 3 || code == 6 || !slot || support(slot)) {
        slot = support(code) && !f.datum ? 4u : code;
      }
    }
    if (!observed) {next->cells.clear();}
    if (!select(f.source,f.generation,f.stamp)) {return false;}
    stamp_ = f.stamp;
    view_ = std::move(next);
    return true;
  }

  std::shared_ptr<const View> at(int64_t now) const
  {
    return fresh(stamp_, now) ? view_ : nullptr;
  }

private:
  std::string source_;
  std::set<std::string> retired_;
  int64_t stamp_ = 0, newest_ = 0;
  uint64_t generation_ = 0;
  std::shared_ptr<const View> view_;
};

struct Point {double x, y;};

struct Snapshot
{
  std::shared_ptr<const View> depth;
  int64_t lidar = 0;
  std::vector<Point> hits;
};

struct Bounds
{
  double left = INFINITY, bottom = INFINITY, right = -INFINITY, top = -INFINITY;

  void include(Point p, double r)
  {
    left = std::min(left, p.x-r);
    right = std::max(right, p.x+r);
    bottom = std::min(bottom, p.y-r);
    top = std::max(top, p.y+r);
  }

  void merge(double * x0, double * y0, double * x1, double * y1) const
  {
    *x0 = std::min(*x0, left);
    *x1 = std::max(*x1, right);
    *y0 = std::min(*y0, bottom);
    *y1 = std::max(*y1, top);
  }
};

struct Overlay
{
  Bounds rendered;
  Snapshot cycle;
  std::vector<Point> edges;

  void replace(Snapshot next, double resolution, double * x0, double * y0,
    double * x1, double * y1)
  {
    rendered.merge(x0,y0,x1,y1);
    rendered = {};
    cycle = std::move(next);
    for (auto p : cycle.hits) {rendered.include(p,resolution);}
    for (auto p : edges) {rendered.include(p,resolution);}
    rendered.merge(x0,y0,x1,y1);
  }

  template<class Mark>
  void paint(int64_t now, Mark mark) const
  {
    if (fresh(cycle.lidar,now)) {
      for (auto p : cycle.hits) {mark(p);}
    }
    if (cycle.depth && fresh(cycle.depth->stamp,now)) {
      for (auto p : edges) {mark(p);}
    }
  }
};

struct Pose {double x = 0, y = 0, yaw = 0;};
struct Body {double length, width;};  // half extents, already padded by the owner
struct Motion {double v, w;};
struct Braking {double linear, angular, hold;};

struct Box
{
  Pose p;
  Body b;
  double c, s, dx, dy;

  Box(Pose pose, Body body)
  : p(pose), b(body), c(std::cos(p.yaw)), s(std::sin(p.yaw)),
    dx(std::abs(c)*b.length + std::abs(s)*b.width),
    dy(std::abs(s)*b.length + std::abs(c)*b.width) {}

  bool overlaps(double x, double y, double half) const
  {
    x -= p.x;
    y -= p.y;
    double r = half*(std::abs(c) + std::abs(s));
    return std::abs(x) < dx + half && std::abs(y) < dy + half &&
      std::abs(x*c + y*s) < b.length + r && std::abs(y*c - x*s) < b.width + r;
  }
};

// Enumerate area intersections with a grid, including rotated cells whose
// interiors have no sample at a target grid centre. Clip before iteration.
template<class Grid, class Visit>
bool intersecting(const Grid & grid, const Box & box, Visit visit)
{
  const double r = grid.getResolution();
  const auto ox = grid.getOriginX(), oy = grid.getOriginY();
  const double left = std::max(0.,std::floor((box.p.x-box.dx-ox)/r));
  const double bottom = std::max(0.,std::floor((box.p.y-box.dy-oy)/r));
  const double right = std::min(double(grid.getSizeInCellsX()),std::ceil((box.p.x+box.dx-ox)/r));
  const double top = std::min(double(grid.getSizeInCellsY()),std::ceil((box.p.y+box.dy-oy)/r));
  if (!(left < right && bottom < top)) {return false;}
  for (unsigned y=bottom; y<top; ++y) {
    for (unsigned x=left; x<right; ++x) {
      double wx,wy;
      grid.mapToWorld(x,y,wx,wy);
      if (box.overlaps(wx,wy,r/2) && visit(x,y,wx,wy)) {return true;}
    }
  }
  return false;
}

// For a cell straddling the original body boundary, clip it to the
// proposed body. A vertex outside the old convex box means new exposure,
// even if the movement is smaller than a cell.
inline bool exposes(const Box & before, const Box & now, double x, double y)
{
  constexpr double half = cell/2;
  if (!before.overlaps(x,y,half)) {return true;}
  const double u = x-before.p.x, v = y-before.p.y;
  const double margin = half*(std::abs(before.c)+std::abs(before.s));
  if (std::abs(u*before.c+v*before.s)+margin <= before.b.length &&
    std::abs(v*before.c-u*before.s)+margin <= before.b.width) {return false;}

  std::array<Point,8> polygon{{
    {x-half,y-half},{x+half,y-half},{x+half,y+half},{x-half,y+half}}};
  size_t count = 4;
  auto clip = [&](double nx, double ny, double limit) {
      if (!count) {return;}
      const auto input = polygon;
      const auto n = count;
      count = 0;
      auto distance = [&](Point p) {
          return nx*(p.x-now.p.x)+ny*(p.y-now.p.y)-limit;
        };
      Point a = input[n-1];
      double da = distance(a);
      for (size_t k=0; k<n; ++k) {
        const auto b = input[k];
        const auto db = distance(b);
        if ((da<0 && db>0) || (da>0 && db<0)) {
          const auto t = da/(da-db);
          polygon[count++] = {a.x+t*(b.x-a.x),a.y+t*(b.y-a.y)};
        }
        if (db<=0) {polygon[count++] = b;}
        a = b;
        da = db;
      }
    };
  clip(now.c,now.s,now.b.length);
  clip(-now.c,-now.s,now.b.length);
  clip(-now.s,now.c,now.b.width);
  clip(now.s,-now.c,now.b.width);
  const double eps = 16*std::numeric_limits<double>::epsilon()*
    (1+std::abs(x)+std::abs(y)+before.b.length+before.b.width);
  for (size_t k=0; k<count; ++k) {
    const auto dx=polygon[k].x-before.p.x, dy=polygon[k].y-before.p.y;
    if (std::abs(dx*before.c+dy*before.s)>before.b.length+eps ||
      std::abs(dy*before.c-dx*before.s)>before.b.width+eps) {return true;}
  }
  return false;
}

// Only the newly swept strip requires observed support. Occlusion, unproven
// surfaces and absence are not free space. The body hides its own interior.
inline bool supported(const View & view, Pose start, Pose pose, Body body)
{
  const Box before(start, body), now(pose, body);
  if (!(std::abs(pose.x/cell - view.x) <= width &&
    std::abs(pose.y/cell - view.y) <= width && std::isfinite(pose.yaw))) {return false;}
  for (int64_t j = std::floor((pose.y-now.dy)/cell); j < (pose.y+now.dy)/cell; ++j) {
    for (int64_t i = std::floor((pose.x-now.dx)/cell); i < (pose.x+now.dx)/cell; ++i) {
      const double x = (i+.5)*cell, y = (j+.5)*cell;
      if (now.overlaps(x,y,cell/2) && !support(view.state(i,j)) &&
        exposes(before,now,x,y)) {return false;}
    }
  }
  return true;
}

template<class Check>
bool stopping(Pose p, Motion m, Body body, Braking brake, Check check)
{
  if (!(std::isfinite(m.v) && std::isfinite(m.w)) ||
    (m.v && !(brake.linear > 0)) || (m.w && !(brake.angular > 0))) {return false;}
  const double radius = std::hypot(body.length, body.width);
  double hold = brake.hold;
  while (m.v || m.w) {
    // Bound the travel of every corner by half a terrain cell per step.
    double dt = cell / (2*(std::abs(m.v) + radius*std::abs(m.w)));
    Motion next = m;
    if (hold > 0) {
      dt = std::min(dt, hold);
      hold -= dt;
    } else {
      if (m.v) {dt = std::min(dt, std::abs(m.v)/brake.linear);}
      if (m.w) {dt = std::min(dt, std::abs(m.w)/brake.angular);}
      auto reduce = [dt](double speed, double a) {
          if (!speed || dt >= std::abs(speed)/a) {return 0.;}
          return std::copysign(std::abs(speed)-a*dt, speed);
        };
      next = {reduce(m.v, brake.linear), reduce(m.w, brake.angular)};
      if (next.v == m.v && next.w == m.w) {return false;}
    }
    const double angle = (m.w + next.w)*.5*dt;
    const double d = (m.v + next.v)*.5*dt;
    p.x += d*std::cos(p.yaw + angle*.5);
    p.y += d*std::sin(p.yaw + angle*.5);
    p.yaw += angle;
    if (!check(p)) {return false;}
    m = next;
  }
  return true;
}
}  // namespace senior_navigation::terrain
