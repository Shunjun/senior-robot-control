#pragma once
#include "depth_surface.hpp"
#include "geometry_tracker.hpp"
#include <cmath>
#include <algorithm>
#include <stdexcept>

namespace minimal_vehicle::depth {
// Calibrated all-heading envelope: full support below a disk covering the
// chassis, grade limit, allowed departure from its plane, and headroom.
struct Capability { double radius,grade,belly,height; };

inline bool supported(const Window& w,const Surface& s,const Capability& c) {
    if (s.risk || s.occluded || !s.fitted || s.clearance_state!=Clearance::sufficient ||
        std::hypot(s.dx,s.dy)>c.grade || c.radius>Window::radius*cell) return false;
    const int n=static_cast<int>(std::ceil(c.radius/cell));
    for (int i=-n;i<=n;++i) for (int j=-n;j<=n;++j) {
        // Include every cell intersecting the calibrated disk, not its enclosing square.
        if (std::hypot(std::max(0.,std::abs(i)-.5),std::max(0.,std::abs(j)-.5))*cell>c.radius)
            continue;
        const auto other=w.at(s.stamp,s.x+i*cell,s.y+j*cell);
        if (!other || other->stamp!=s.stamp || !other->fitted || other->risk || other->occluded ||
            other->datum!=s.datum || other->clearance_state!=Clearance::sufficient ||
            std::fmax(other->clearance,other->ray_clearance)<c.height+other->error ||
            std::hypot(other->dx,other->dy)>c.grade ||
            std::abs(other->z-s.height(other->x,other->y))+s.error+other->error>
                std::min(step_height,c.belly)) return false;
    }
    return true;
}

// Compare the two fitted height intervals at an identical horizontal point.
// Step height is a vehicle limit, not an allowance for moving objects.
inline bool agrees(const Surface& a,const Surface& b) {
    const double error=a.error+b.error;
    const double rounding=16*std::numeric_limits<double>::epsilon()*(1+std::abs(a.z)+std::abs(b.z));
    return error<=step_height && std::abs(a.height(b.x,b.y)-b.z)<=error+rounding &&
        std::abs(b.height(a.x,a.y)-a.z)<=error+rounding;
}

inline double break_height(const Surface& a,const Surface& b) {
    const double x=(a.x+b.x)/2,y=(a.y+b.y)/2;
    const double gap=a.height(x,y)-b.height(x,y);
    return std::abs(gap)>step_height+a.error+b.error ? gap : 0;
}

// Both sides must agree across captures. A stationary curb next to a
// moving object cannot vouch for the changing height on the other side.
inline unsigned repeated_edges(const Window& w,const Surface& s,const Surface& old) {
    unsigned sides=0,bit=1;
    for (auto d : {Point{cell,0,0},Point{-cell,0,0},Point{0,cell,0},Point{0,-cell,0}}) {
        bit<<=1;
        const auto b=w.at(s.stamp,s.x+d.x,s.y+d.y);
        const auto prior=w.at(old.stamp,s.x+d.x,s.y+d.y);
        if (!b || !prior || b->stamp!=s.stamp || prior->stamp!=old.stamp ||
            b->datum!=s.datum || prior->datum!=s.datum || !b->fitted || !prior->fitted ||
            b->occluded || prior->occluded || !agrees(*b,*prior)) continue;
        if (break_height(s,*b)*break_height(old,*prior)>0) sides|=bit;
    }
    return sides;
}

// One assessment per touched slot. Boundary and slope hazards must agree
// across two consecutive comparisons (a two-frame pause is insufficient).
// Low undersides also need an independent view of the same gap.
struct Witness {
    Time stamp=0;
    unsigned sides=0;
    bool pass=false,grade_pair=false,low_pair=false,changed_view=false;
};
struct EvidenceHistory {
    std::vector<Witness> slots;
    std::uint64_t generation=0;
    Time stamp=0;
};

inline bool low(const Surface& s,const Frame& frame) {
    return frame.required_clearance && s.clearance_state==Clearance::insufficient &&
        s.clearance+s.error<*frame.required_clearance;
}

inline bool same_grade(const Surface& a,const Surface& b) {
    // Compare across one cell, even if both fits pivot on the same point.
    return std::hypot(a.dx-b.dx,a.dy-b.dy)*cell<=a.error+b.error+
        16*std::numeric_limits<double>::epsilon()*(1+std::abs(a.z)+std::abs(b.z));
}

inline unsigned confirm(const Window& w,const Surface& s,const Frame& now,const Frame& before,
                        const Witness& prior,Witness& current,bool steep,double grade) {
    if (prior.stamp!=before.stamp || s.occluded || !s.fitted) return 0;
    const auto old=w.at(before.stamp,s.x,s.y);
    if (!old || old->stamp!=before.stamp || old->generation!=s.generation || old->datum!=s.datum ||
        old->occluded || !old->fitted || !agrees(*old,s)) return 0;
    if (s.edge || old->edge) {
        if (s.edge && old->edge) current.sides=repeated_edges(w,s,*old);
        return (current.sides & prior.sides)?3:0;
    }
    if (!same_grade(s,*old)) return 0;
    if (current.pass && prior.pass) return 1;
    current.grade_pair=steep && std::hypot(old->dx,old->dy)>grade;
    if (current.grade_pair && prior.grade_pair) return 2;
    if (!low(s,now) || !low(*old,before)) return 0;
    const double rounding=16*std::numeric_limits<double>::epsilon()*(1+s.clearance+old->clearance);
    if (std::abs(s.clearance-old->clearance)>s.error+old->error+rounding) return 0;
    current.low_pair=true;
    current.changed_view=std::floor(now.body_x/cell)!=std::floor(before.body_x/cell) ||
                         std::floor(now.body_y/cell)!=std::floor(before.body_y/cell);
    return prior.low_pair && (current.changed_view || prior.changed_view)?2:0;
}

template<class Message>
void observe_frame(const Window& w,EvidenceHistory& history,Time previous,const std::string& source,
                   const std::optional<Capability>& capability,Message& live,Message& stable) {
    const auto now=w.frame_at(w.last_stamp());
    if (!now || now->stamp!=w.last_stamp()) return;
    live.source=source;
    live.stamp=now->stamp;
    live.previous=previous;
    live.generation=w.generation();
    live.datum=now->datum;
    live.origin_x=static_cast<int>(std::floor(now->body_x/cell))-Window::radius;
    live.origin_y=static_cast<int>(std::floor(now->body_y/cell))-Window::radius;
    stable=live;
    const auto before=w.frame_at(previous);
    const bool paired=now->datum && before && before->stamp==previous && previous<now->stamp &&
        before->datum==now->datum && history.generation==w.generation() && history.stamp==previous;
    history.slots.resize(Window::width*Window::width);
    history.generation=w.generation();
    history.stamp=now->stamp;
    const double grade=capability?capability->grade:std::numeric_limits<double>::infinity();
    for (const auto index:w.touched()) {
        const auto& s=w.surface(index);
        const unsigned x=static_cast<int>(std::floor(s.x/cell))-live.origin_x;
        const unsigned y=static_cast<int>(std::floor(s.y/cell))-live.origin_y;
        const auto pos=x|(y<<9);
        const bool steep=s.fitted && std::hypot(s.dx,s.dy)>grade;
        Witness next;
        next.stamp=s.stamp;
        next.pass=capability && supported(w,s,*capability);
        const unsigned state=s.edge?3:(s.risk || steep)?6:s.occluded?5:next.pass?1:s.fitted?4:0;
        if (state) live.cells.push_back(pos|(state<<18));

        if (paired) {
            const auto code=confirm(w,s,*now,*before,history.slots[index],next,steep,grade);
            if (code) stable.cells.push_back(pos|(code<<18));
        }
        history.slots[index]=next;
    }
}

// A generation change invalidates spatial associations, not the ROS
// clock. Only the owner of the recorded epoch can reset the watermark.
template<class Record>
std::uint64_t advance_watermark(const Record& record,std::uint64_t generation,std::uint64_t through) {
    if (generation>record.generation) throw std::invalid_argument("retired terrain generation");
    for (const auto& capture:record.depth) {
        if (capture.stamp<=0 || static_cast<std::uint64_t>(capture.stamp)<=through)
            throw std::invalid_argument("reused terrain capture");
        through=capture.stamp;
    }
    return through;
}

// The current sweep carries all newly witnessed frames in capture order.
// A journal replay has no access to the current depth window.
template<class Record,class Transform>
std::vector<native::DepthCell> decode_frames(const Record& record,Time end,Transform logical) {
    std::vector<native::DepthCell> cells;
    Time last=0;
    for (const auto& frame:record.depth) {
        if (frame.source!=record.sweep.prediction_source || frame.generation!=record.generation ||
            frame.datum<=0 || frame.datum>frame.previous || frame.previous>=frame.stamp ||
            frame.stamp<=last || frame.stamp>end)
            throw std::invalid_argument("depth capture binding");
        last=frame.stamp;
        for (auto word:frame.cells) {
            const auto state=word>>18,x=word&511u,y=(word>>9)&511u;
            if ((state<1 || state>3) || x>=Window::width || y>=Window::width)
                throw std::invalid_argument("invalid witnessed depth cell");
            cells.push_back({logical((double(frame.origin_x)+x+.5)*cell,
                                     (double(frame.origin_y)+y+.5)*cell),std::uint8_t(state),frame.stamp});
        }
    }
    return cells;
}
}
