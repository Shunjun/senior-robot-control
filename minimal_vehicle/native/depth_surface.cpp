#include "depth_surface.hpp"
#include <algorithm>
#include <cmath>

namespace minimal_vehicle::depth {
Point transform(Point p,Pose a) {
    auto rotate=[](double& x,double& y,double angle) {
        const double c=std::cos(angle),s=std::sin(angle),u=x;
        x=c*x-s*y;
        y=s*u+c*y;
    };
    rotate(p.y,p.z,a.roll);
    rotate(p.z,p.x,a.pitch);
    rotate(p.x,p.y,a.yaw);
    return {p.x+a.x,p.y+a.y,p.z+a.z};
}
namespace {
int grid(double x) { return static_cast<int>(std::floor(x/cell)); }
bool valid(double x) {
    // Leave room for window and stencil offsets before converting to int.
    return std::abs(x/cell)<std::numeric_limits<int>::max()-512;
}
bool exceeds(double dz,double scale) {
    return std::abs(dz)>step_height+16*std::numeric_limits<double>::epsilon()*(1+scale);
}
}

Projector::Projector(Camera c,Pose mount,Pose body):camera_(c) {
    origin_=transform({mount.x,mount.y,mount.z},body);
    mount.x=mount.y=mount.z=0;
    body.x=body.y=body.z=0;
    right_=transform(transform({1,0,0},mount),body);
    down_=transform(transform({0,1,0},mount),body);
    forward_=transform(transform({0,0,1},mount),body);
}
Point Projector::operator()(double u,double v,double z) const {
    const double x=(u-camera_.cx)*z/camera_.fx;
    const double y=(v-camera_.cy)*z/camera_.fy;
    return {origin_.x+x*right_.x+y*down_.x+z*forward_.x,
            origin_.y+x*right_.y+y*down_.y+z*forward_.y,
            origin_.z+x*right_.z+y*down_.z+z*forward_.z};
}

Point Projector::pixel(Point p) const {
    auto dot=[&](Point axis) {
        return (p.x-origin_.x)*axis.x+(p.y-origin_.y)*axis.y+(p.z-origin_.z)*axis.z;
    };
    const double z=dot(forward_);
    if (!(z>0)) return {0,0,0};
    return {camera_.cx+camera_.fx*dot(right_)/z,camera_.cy+camera_.fy*dot(down_)/z,z};
}

bool RayImage::inside(Point p) const {
    return p.z>0 && std::isfinite(p.z) && p.x>=-.5 && p.y>=-.5 &&
        p.x<width_-.5 && p.y<height_-.5;
}

std::size_t RayImage::pixel(Point p) const {
    return std::size_t(p.y+.5)*width_+std::size_t(p.x+.5);
}

RayImage::RayImage(Projector project,std::uint32_t width,std::uint32_t height,
                   const std::vector<Point>& points)
    :project_(project),width_(width),height_(height),depth_(std::size_t(width)*height) {
    for (auto point:points) {
        const auto p=project_.pixel(point);
        if (!inside(p)) continue;
        auto& z=depth_[pixel(p)];
        if (!z || p.z<z) z=p.z;
    }
}

// Walk only pixels intersecting the projected vertical segment. Inverse
// optical depth is affine along its image. Each pixel must see through
// the farthest end of its interval, including the measured foot.
bool RayImage::clears(Point ground,double height) const {
    const auto a=project_.pixel(ground);
    ground.z+=height;
    const auto b=project_.pixel(ground);
    if (!inside(a) || !inside(b) || pixel(a)==pixel(b)) return false;
    // At an exact pixel boundary the final DDA interval may have zero length.
    if (depth_[pixel(b)]<b.z) return false;
    const double du=b.x-a.x,dv=b.y-a.y;
    int u=int(a.x+.5),v=int(a.y+.5);
    auto crossing=[](int i,double start,double delta) {
        return delta ? (i+(delta>0?.5:-.5)-start)/delta : 2.;
    };
    double t=0;
    for (;;) {
        const double x=crossing(u,a.x,du),y=crossing(v,a.y,dv);
        const double next=std::min({1.,x,y});
        const double far=a.z>=b.z?t:next;
        if (u<0 || v<0 || unsigned(u)>=width_ || unsigned(v)>=height_) return false;
        const double z=depth_[std::size_t(v)*width_+u];
        if (!z || z*((1-far)/a.z+far/b.z)<1-16*std::numeric_limits<double>::epsilon())
            return false;
        if (next>=1) return true;
        if (x<=y) u+=du>0?1:-1;
        if (y<=x) v+=dv>0?1:-1;
        t=next;
    }
}

void History::add(Time t,std::optional<Pose> pose) {
    if(t<=0 || (!samples_.empty() && samples_.back().t>=t)) return;
    samples_.push_back({t,pose});
    while(samples_.size()>4096 || t-samples_.front().t>history_ns) samples_.pop_front();
}
std::optional<Pose> History::at(Time t) const {
    auto it=std::lower_bound(samples_.begin(),samples_.end(),t,
        [](const Entry& a,Time b){return a.t<b;});
    if(it==samples_.end()) return {};
    if(it->t==t) return it->pose;
    if(it==samples_.begin() || !it->pose || !std::prev(it)->pose) return {};
    const auto& before=*std::prev(it);
    const auto a=*before.pose,b=*it->pose;
    double f=double(t-before.t)/(it->t-before.t);
    auto angle=[f](double x,double y){return x+f*std::remainder(y-x,2*std::acos(-1.));};
    return Pose{a.x+f*(b.x-a.x),a.y+f*(b.y-a.y),a.z+f*(b.z-a.z),
                angle(a.roll,b.roll),angle(a.pitch,b.pitch),angle(a.yaw,b.yaw)};
}

Window::Window(): slots_(width*width) {}
void Window::reset() {
    if(last_) std::fill(slots_.begin(),slots_.end(),Slot{});
    delta_.clear();
    touched_.clear();
    frame_=previous_frame_={};
    last_=0;
    offset_=0;
    ++generation_;
}
int Window::index(int x,int y) {
    auto wrap=[](int n){return (n%width+width)%width;};
    return wrap(y)*width+wrap(x);
}
void Window::roll(int x,int y) {
    auto entering=[](int a,int b,auto clear) {
        const int sign=b>a?1:-1;
        for(int i=0;i<width && i<std::abs(Time(b)-a);++i)
            clear(b+sign*(radius-i));
    };
    entering(cx_,x,[&](int col){
        for(int j=y-radius;j<=y+radius;++j) slots_[index(col,j)]={};
    });
    entering(cy_,y,[&](int row){
        for(int i=x-radius;i<=x+radius;++i) slots_[index(i,row)]={};
    });
    cx_=x;
    cy_=y;
}
const Window::Slot* Window::find(double x,double y) const {
    if(!valid(x) || !valid(y)) return nullptr;
    const int i=grid(x),j=grid(y);
    if(std::abs(Time(i)-cx_)>radius || std::abs(Time(j)-cy_)>radius) return nullptr;
    return &slots_[index(i,j)];
}

std::optional<Frame> Window::frame_at(Time t) const {
    const auto& f=frame_.stamp<=t ? frame_ : previous_frame_;
    if(!f.stamp || f.stamp>t || t-f.stamp>=live_age_ns) return {};
    return f;
}

std::optional<Surface> Window::at(Time t,double x,double y) const {
    const auto slot=find(x,y);
    if(!slot || t<=0) return {};
    const auto& s=slot->latest.stamp<=t?slot->latest:slot->previous;
    if(!s.stamp || s.stamp>t || t-s.stamp>=live_age_ns) return {};
    return s;
}

std::optional<Observation> Window::reference(Time t,double x,double y) const {
    const auto slot=find(x,y);
    if(!slot || !slot->support.stamp || slot->support.stamp>t) return {};
    return slot->support;
}

// Try each one-sided pair. Fit through actual sample coordinates, then
// check the next sample on each side before accepting a continuous plane.
void Window::fit(Surface& s) const {
    const int x=grid(s.x),y=grid(s.y);
    auto sample=[&](int i,int j)->const Point* {
        if(std::abs(i-cx_)>radius || std::abs(j-cy_)>radius) return nullptr;
        const auto& slot=slots_[index(i,j)];
        return slot.frame==s.stamp ? &slot.low : nullptr;
    };
    double best=std::numeric_limits<double>::infinity();
    for(int i:{-1,1}) for(int j:{-1,1}) {
        const auto a=sample(x+i,y), b=sample(x,y+j);
        const auto u=sample(x+2*i,y), v=sample(x,y+2*j);
        if(!a || !b || !u || !v) continue;
        const double ax=a->x-s.x, ay=a->y-s.y, az=a->z+offset_-s.z;
        const double bx=b->x-s.x, by=b->y-s.y, bz=b->z+offset_-s.z;
        const double det=ax*by-ay*bx;
        if(!det) continue;
        const double dx=(az*by-ay*bz)/det, dy=(ax*bz-az*bx)/det;
        if(!std::isfinite(dx) || !std::isfinite(dy)) continue;
        auto residual=[&](Point p) {
            return std::abs(p.z+offset_-s.z-dx*(p.x-s.x)-dy*(p.y-s.y));
        };
        const double error=std::max(residual(*u),residual(*v));
        if(error<best) {
            best=error;
            s.dx=dx;
            s.dy=dy;
        }
    }
    s.error+=best;
    s.fitted=std::isfinite(s.error) && !exceeds(best,std::abs(s.z));
    if(!s.fitted) {
        s.dx=s.dy=0;
        s.risk=std::isfinite(best); // measured discontinuity, no reliable plane
    }
}

// Restrict the overlap estimate to a single connected reference. A new
// patch has its own zero and cannot silently move an existing patch.
Window::Alignment Window::align(Time t,double x,double y,const std::vector<int>& touched,
        std::vector<std::pair<double,double>>& offsets) const {
    // A visible floor beneath a measured underside is usable for
    // registration only. Never expose it as a traversable reference.
    auto reference_floor=[&](const Slot& slot)->const Observation& {
        const auto& s=slot.latest;
        if (s.stamp==frame_.stamp && s.fitted && !s.occluded && !s.edge &&
            s.clearance_state==Clearance::insufficient) return s;
        return slot.support;
    };
    const Observation* anchor=nullptr;
    for(int k:touched) {
        const auto& floor=reference_floor(slots_[k]);
        if(floor.stamp && (!anchor || floor.stamp>anchor->stamp)) anchor=&floor;
    }
    if(!anchor) return {t,0,0};
    const auto datum=anchor->datum;
    for(int k:touched) {
        const auto& slot=slots_[k];
        const auto& old=reference_floor(slot);
        if(old.datum!=datum) continue;
        const auto p=slot.low;
        const double offset=old.height(p.x,p.y)-p.z;
        // The body can move from a ramp onto a landing. Compare observed
        // vertical motion with both local slopes and the measured XY travel.
        const double bx=old.stamp==frame_.stamp ? frame_.body_x : slot.body_x;
        const double by=old.stamp==frame_.stamp ? frame_.body_y : slot.body_y;
        const double vx=x-bx, vy=y-by;
        const double local=old.dx*vx+old.dy*vy;
        const auto start=reference(old.stamp,bx,by);
        const double initial=start && start->datum==datum ? start->dx*vx+start->dy*vy : local;
        const double rise=offset-old.origin_z;
        const double expected=std::clamp(rise,std::min({0.,local,initial}),
                                              std::max({0.,local,initial}));
        if(exceeds(rise-expected,std::abs(offset)+std::abs(old.origin_z))) continue;
        offsets.emplace_back(vx==0 && vy==0 ? old.origin_z : offset,old.error);
    }
    if(offsets.empty()) return {0,anchor->origin_z,std::numeric_limits<double>::infinity()};

    // Already ordered (including uniform) offsets need only a linear scan.
    auto median=[&] {
        if(!std::is_sorted(offsets.begin(),offsets.end()))
            std::sort(offsets.begin(),offsets.end());
        return offsets[offsets.size()/2];
    };
    const auto center=median();
    for(auto& z:offsets) z.first=std::abs(z.first-center.first);
    return {datum,center.first,center.second+median().first};
}

bool Window::update(Time t,double x,double y,const std::vector<Point>& points,
                    std::optional<double> required,const RayImage* rays) {
    if(t<=last_ || !valid(x) || !valid(y)) return false;
    delta_.clear();
    touched_.clear();
    auto& touched=touched_;
    std::vector<std::pair<double,double>> offsets;
    const auto limit=std::min(points.size(),slots_.size());
    touched.reserve(limit);
    offsets.reserve(limit);
    delta_.reserve(limit);
    const int cx=grid(x),cy=grid(y);
    for(auto p:points) {
        if(!valid(p.x)||!valid(p.y)||!std::isfinite(p.z)) continue;
        const int i=grid(p.x),j=grid(p.y);
        if(std::abs(Time(i)-cx)>radius || std::abs(Time(j)-cy)>radius) continue;
        if(touched.empty()) roll(cx,cy);
        const int k=index(i,j);
        auto& slot=slots_[k];
        if(slot.frame!=t) {
            touched.push_back(k);
            slot.frame=t;
            slot.low=p;
        } else {
            if(p.z<slot.low.z) slot.low=p;
        }
    }
    last_=t;
    if(touched.empty()) return false;
    const auto alignment=align(t,x,y,touched,offsets);
    offset_=alignment.offset;
    previous_frame_=frame_;
    frame_={t,alignment.datum,x,y,offset_,required};
    frame_.alignment_error=alignment.error;
    if(frame_.datum && frame_.datum==previous_frame_.datum) {
        frame_.travel={x-previous_frame_.body_x,y-previous_frame_.body_y,offset_-previous_frame_.origin_z};
        frame_.travel_error=previous_frame_.alignment_error+alignment.error;
    }
    for(int k:touched) {
        auto& slot=slots_[k];
        const auto p=slot.low;
        slot.previous=slot.latest;
        auto& s=slot.latest;
        s=Surface{Observation{t,p.x,p.y,p.z+offset_}};
        s.datum=alignment.datum;
        s.generation=generation_;
        s.error=alignment.error;
        s.origin_z=offset_;
        // A raised return can mask the old support. Report the measured
        // separation as provisional clearance, never refresh the old ground.
        const auto& old=slot.support;
        if(!s.datum || (old.stamp && old.datum!=s.datum)) {
            s.occluded=true;
            s.fitted=false;
            continue;
        }
        fit(s);
        if(old.stamp) {
            const double rise=s.z-old.height(p.x,p.y);
            if(rise>0 && exceeds(rise,std::abs(s.z)+std::abs(old.z))) {
                s.occluded=true;
                s.clearance=rise;
            }
        }
    }
    // A nearer underside can share the cell with a higher surface. Retain
    // the nearest return outside the shared ground/step tolerance.
    for(auto p:points) {
        if(!valid(p.x)||!valid(p.y)||!std::isfinite(p.z)) continue;
        const int i=grid(p.x),j=grid(p.y);
        if(std::abs(Time(i)-cx)>radius || std::abs(Time(j)-cy)>radius) continue;
        auto& s=slots_[index(i,j)].latest;
        if(!s.fitted || s.occluded) continue;
        const double gap=p.z+offset_-s.height(p.x,p.y);
        if(gap>0 && exceeds(gap,std::abs(s.z)) &&
           (!std::isfinite(s.clearance) || gap<s.clearance)) s.clearance=gap;
    }
    for(int k:touched) {
        auto& slot=slots_[k];
        auto& s=slot.latest;
        if (rays && required && *required>0 && s.fitted && !s.occluded &&
            !std::isfinite(s.clearance) && rays->clears(slot.low,*required+s.error)) {
            s.ray_clearance=*required+s.error;
            s.clearance_state=Clearance::sufficient;
        } else if(required && *required>0 && std::isfinite(*required) && std::isfinite(s.clearance)) {
            s.clearance_state=s.clearance<*required ? Clearance::insufficient : Clearance::sufficient;
            if(s.clearance_state==Clearance::insufficient) s.risk=true;
        }
        for(auto d:{Point{cell,0,0},Point{-cell,0,0},Point{0,cell,0},Point{0,-cell,0}}) {
            auto other=at(t,s.x+d.x,s.y+d.y);
            if(!other || other->stamp!=t || !other->fitted || !s.fitted) continue;
            const double u=(s.x+other->x)/2,v=(s.y+other->y)/2;
            if(exceeds(s.height(u,v)-other->height(u,v),std::abs(s.z)+std::abs(other->z)))
                s.edge=s.risk=true;
        }
        if(s.fitted && !s.risk && !s.occluded) {
            slot.support=s;
            slot.body_x=x;
            slot.body_y=y;
        }
        if(s.fitted && !s.occluded && (!s.risk || s.edge)) delta_.push_back(s);
    }
    return true;
}
}
