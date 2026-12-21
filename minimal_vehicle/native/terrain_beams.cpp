#include "terrain_beams.hpp"
#include "n10plus_geometry_profile.hpp"

namespace minimal_vehicle::telemetry {

std::optional<lslidar_driver::BodyFilter> installed_filter(const std::vector<double>& config,
                                                         depth::Pose mount) {
    auto filter=lslidar_driver::BodyFilter::from_parameters(config);
    if(!filter) return {};
    const double x=mount.x,y=mount.y;
    mount.x=mount.y=mount.z=0;
    const auto u=depth::transform({1,0,0},mount), v=depth::transform({0,1,0},mount);
    const double projection[]={x,y,u.x,v.x,u.y,v.y};
    for(int i=0;i<6;++i)
        if(std::abs(config[i+2]-projection[i])>1e-9) return {}; // BodyFilter rotation tolerance
    return filter;
}

namespace {
using namespace depth;

// Select before considering validity. An unlocatable nearer return still
// occludes the other echo. Never promote a masked or incomplete zero pair.
std::size_t select(const deskew::Sweep& sweep, std::size_t first, std::size_t end,
                   const TerrainInput& input,std::vector<BeamDecision>& decisions) {
    const auto& raw=sweep.beams;
    auto nearest=end;
    for(auto i=first;i<end;++i) {
        if(raw[i].raw_mm && (nearest==end || raw[i].raw_mm<raw[nearest].raw_mm))
            nearest=i;
    }
    // timed_message masks body HITs as UNKNOWN. A valid farther return
    // at this same bearing rules out the angle mask and upper range limit.
    if(end-first==2 && nearest!=end && input.filter) {
        const auto other=nearest==first ? first+1 : first;
        const auto& near=raw[nearest];
        const auto& far=raw[other];
        if(near.state==deskew::State::unknown && far.state==deskew::State::hit &&
           near.time==far.time && near.angle==far.angle && far.raw_mm>near.raw_mm &&
           input.min_range>=0 && near.raw_mm*.001>=input.min_range &&
           input.filter->contains(near.angle,near.raw_mm) &&
           !input.filter->contains(far.angle,far.raw_mm)) {
            decisions[nearest].body_return=true;
            return other;
        }
    }
    if(nearest!=end) return nearest;
    return end-first==2 && deskew::clear_pair(raw[first],raw[first+1],sweep.end_time) ? first : end;
}

// XY comes from the pre-update EKF. Compare the rise predicted by the
// attitude tangent with measured motion across overlapping depth frames.
// No measurement of the ground directly under either chassis is required.
struct Height {
    double origin, error, dx, dy;
};

Height body_height(const Window& w,const Frame& f,const Pose& body,const Surface& near) {
    const double dx=body.x-f.body_x, dy=body.y-f.body_y;
    const auto n=transform({0,0,1},{0,0,0,body.roll,body.pitch,body.yaw});
    const double gx=-n.x/n.z, gy=-n.y/n.z;
    const double rise=gx*dx+gy*dy;
    double error=std::abs(rise-near.dx*dx-near.dy*dy);
    // Historical geometry can expose a change of slope at the body.
    // It cannot supply a live clearance or extend the ray.
    const auto old=w.reference(f.stamp,f.body_x,f.body_y);
    if(old && old->generation==w.generation() && old->datum==f.datum)
        error=std::max(error,std::abs(rise-old->dx*dx-old->dy*dy));
    const auto& p=f.travel;
    const double travel=std::hypot(p.x,p.y);
    if(travel>0) {
        const double disagreement=std::abs(p.z-near.dx*p.x-near.dy*p.y);
        error+=(disagreement+f.travel_error)*std::hypot(dx,dy)/travel;
    }
    return {f.origin_z+rise,error,gx,gy};
}

bool supported(const Surface& s,const BeamDecision& d) {
    return s.stamp==d.stamp && s.generation==d.generation && s.datum && s.datum==d.datum && s.fitted &&
           !s.occluded && !s.risk && !s.edge;
}

// A physical return keeps its independent obstacle flag unless the latest
// measured plane actually intersects it. Ambiguous hits never write a wall.
void endpoint(const Surface& s,Point a,Point b,double range,Height height,
              double position_error,BeamDecision& d) {
    const double gap=b.z+height.origin-s.height(b.x,b.y);
    const double approach=a.z+height.origin-s.height(a.x,a.y)-gap;
    // A common XY shift changes both predicted body height and terrain
    // height. Only their gradient difference changes separation.
    const double error=s.error+height.error+
        position_error*std::hypot(s.dx-height.dx,s.dy-height.dy);
    const double incidence=std::abs(approach)/range;
    if(approach>0 && std::abs(gap)+error<=.001*incidence) {
        d.ground=true;
        d.obstacle=false;
        return;
    }
    // Depth input supports millimetre samples. The existing N10 range
    // error projects onto this plane, as does horizontal pose uncertainty.
    const double ambiguity=error+.001+native::n10plus_geometry_profile.range_sigma_m*incidence;
    if(gap>ambiguity) d.match=d.hit=true;
}

bool inside(const Surface& s,Point p,Height height,const Frame& frame) {
    const double h=p.z+height.origin-s.height(p.x,p.y);
    const double error=s.error+height.error;
    if(!(h>error)) return false;
    if(std::isfinite(s.clearance) && h+error>=s.clearance) return false;
    const auto ceiling=frame.required_clearance;
    return !ceiling || !(*ceiling>0) || h+error<=*ceiling;
}

// Before the first surface only lidar can support a prefix. Once the
// ray enters observed terrain, never resume it beyond a gap or an edge.
void evaluate(const Window& w,const Pose& body,Time t,Point a,Point b,double range,
              double position_error,BeamDecision& d) {
    d.generation=w.generation();
    const auto frame=w.frame_at(t);
    if(frame) {
        d.stamp=frame->stamp;
        d.datum=frame->datum;
    }
    const double dx=b.x-a.x,dy=b.y-a.y,dz=b.z-a.z;
    const double length=std::hypot(dx,dy);
    if(length<=std::numeric_limits<double>::epsilon()*range || std::abs(dz)>=range) return;
    // With no local plane, retain the planar lidar model only while its
    // vertical drift is within the existing N10 measurement error budget.
    const bool planar=std::abs(dz)<=native::n10plus_geometry_profile.range_sigma_m;
    auto boundary=[](double x,double delta) {
        if(!delta) return std::numeric_limits<double>::infinity();
        const double edge=delta>0 ? std::floor(x/cell)+1 : std::ceil(x/cell)-1;
        return std::max(0.,(edge*cell-x)/delta);
    };
    auto point=[&](double f) { return Point{a.x+f*dx,a.y+f*dy,a.z+f*dz}; };
    double tx=boundary(a.x,dx),ty=boundary(a.y,dy);
    std::optional<Height> height;
    double u=frame ? 0 : 1;
    bool observed=false;
    while(u<1) {
        const double v=std::min({1.,tx,ty});
        const auto mid=point((u+v)/2);
        const auto s=w.at(t,mid.x,mid.y);
        if(s && (s->risk || s->edge || s->occluded)) break;
        const bool current=s && supported(*s,d);
        if(!current && (observed || (s && s->stamp==d.stamp))) break;
        if(current) observed=true;
        if(current && d.attitude) {
            if(!height) {
                height=body_height(w,*frame,body,*s);
                // Bridge the initial camera blind area with the measured
                // incoming tangent only if the beam stays in its height band.
                if(!inside(*s,a,*height,*frame)) return;
            }
            if(!inside(*s,point(u),*height,*frame)) break;
            if(v==1 && d.obstacle) {
                const auto end=w.at(t,b.x,b.y);
                if(!end || !supported(*end,d)) break;
                endpoint(*end,a,b,range,*height,position_error,d);
                if(!d.hit) return;
                if(!inside(*end,b,*height,*frame)) {
                    d.match=d.hit=false;
                    break;
                }
            }
            if(!inside(*s,point(v),*height,*frame)) break;
        }
        if(tx==v) tx+=cell/std::abs(dx);
        if(ty==v) ty+=cell/std::abs(dy);
        u=v;
    }
    if(!height && !planar) return;
    if(u<1) d.hit=d.match=false;
    else if(!height) d.hit=d.match=d.obstacle;
    d.lidar_only=!height;
    d.free_m=d.revoke_m=u*length;
}
}

TerrainResult classify(const deskew::Sweep& sweep,const deskew::Prediction& prediction,
                       const TerrainInput& input) {
    // Deskew the body once. Rotate the physical mount and beam at acquisition
    // before composing with that relative pose. Never rotate a deskewed endpoint.
    const auto relative=deskew::compensate(sweep,prediction,{});
    auto out=std::make_shared<deskew::Result>(*relative);
    const auto reference=deskew::sample(prediction,sweep.end_time);
    std::vector<BeamDecision> decisions(out->beams.size());
    for(std::size_t first=0,end;first<out->beams.size();first=end) {
        const auto& raw=sweep.beams[first];
        end=first+1;
        while(end<sweep.beams.size() && sweep.beams[end].packet==raw.packet &&
              sweep.beams[end].group==raw.group) ++end;
        const auto selected=select(sweep,first,end,input,decisions);
        if(selected!=end) decisions[selected].selected=true;
        for(auto i=first;i<end;++i) {
            auto& beam=out->beams[i];
            if(!beam.geometry_valid) continue;
            auto& d=decisions[i];
            const auto t=std::llround(beam.raw.time*1e9L);
            const auto pose=input.poses.at(t);
            d.attitude=pose.has_value();
            const depth::Pose tilt{0,0,0,pose?pose->roll:0,pose?pose->pitch:0,0};
            const auto r=deskew::beam_range(sweep,i);
            const double angle=beam.raw.angle;
            const auto a=depth::transform({input.mount.x,input.mount.y,input.mount.z},tilt);
            const auto b=depth::transform(depth::transform(
                {r*std::cos(angle),r*std::sin(angle),0},input.mount),tilt);
            const auto relative_body=beam.origin;
            beam.origin=deskew::compose(relative_body,{a.x,a.y,input.mount.yaw});
            beam.endpoint=deskew::compose(relative_body,{b.x,b.y,0});
            beam.position_uncertainty+=std::hypot(a.x,a.y)*beam.yaw_uncertainty;
            if(!d.selected) continue;
            d.obstacle=beam.state==deskew::State::hit;
            // XY and yaw must come from the same frozen trajectory as
            // matching, even if a prior scan corrected the latest gyro node.
            const auto at=deskew::compose(reference->pose,relative_body);
            const depth::Pose world{at.x,at.y,0,0,0,at.yaw};
            const depth::Pose body{at.x,at.y,0,tilt.roll,tilt.pitch,at.yaw};
            evaluate(input.window,body,t,depth::transform(a,world),depth::transform(b,world),
                     r,beam.position_uncertainty,d);
        }
    }
    return {std::move(out),std::move(decisions)};
}
}
