#pragma once
#include "sweep_geometry.hpp"
#include "terrain_evidence.hpp"
#include <tuple>

namespace minimal_vehicle::native {
// One slot per firing even when neither return has a use. A gap separates
// contours. Keep the original echo index, including when echo 1 wins.
template<class Record,class Transform>
std::vector<GeometryBeam> terrain_view(const Record& record,Transform transform,bool matching) {
    const auto rays=terrain_geometry(record,transform);
    const auto& raw=record.sweep.raw.beams;
    std::vector<GeometryBeam> view;
    view.reserve(raw.size()/2+1);
    auto ray=rays.begin();
    for (std::size_t i=0,j;i<raw.size();i=j) {
        j=i+1;
        if (j<raw.size() && raw[j].packet==raw[i].packet && raw[j].group==raw[i].group) ++j;
        auto& beam=view.emplace_back(GeometryBeam{i,BeamKind::invalid,{},{}});
        if (ray==rays.end() || ray->index>=j) continue;
        beam.index=ray->index;
        beam.origin_odom=ray->origin;
        beam.position_error_m=record.sweep.beams[ray->index].position_uncertainty;
        beam.endpoint_odom=matching ? ray->match : ray->hit;
        if (beam.endpoint_odom) beam.kind=BeamKind::hit;
        if (!matching) {
            beam.prefix=BeamPrefix{ray->free_end,ray->revoke_end,ray->obstacle};
            if (raw[ray->index].state==raw[ray->index].CLEAR && ray->free_end) {
                beam.kind=BeamKind::clear;
                beam.endpoint_odom=ray->free_end;
            }
        }
        ++ray;
    }
    return view;
}

// The SDK consumes the projected scan directly. Reject a scan that carries
// any other endpoint, even if its CDR lengths and outer digest are valid.
template<class Record>
void validate_terrain(const Record& record) {
    const auto& s=record.sweep;
    const auto& raw=s.raw.beams;
    const auto& scan=s.projection;
    if (raw.size()!=record.decisions.size() || raw.size()!=s.beams.size() || scan.ranges.empty())
        throw std::invalid_argument("terrain size");
    std::vector<float> ranges(scan.ranges.size(),std::numeric_limits<float>::quiet_NaN());
    for (std::size_t i=0;i<raw.size();++i) {
        const auto& r=raw[i];
        const auto& b=s.beams[i];
        const auto& d=record.decisions[i];
        if (!r.packet || r.group>=16 || r.echo>1 || r.state>r.CLEAR ||
            (i && std::tie(r.packet,r.group,r.echo)<=
                std::tie(raw[i-1].packet,raw[i-1].group,raw[i-1].echo)) ||
            !std::isfinite(r.angle) || !(r.time>0 && r.time<=r.received_at && r.received_at<=s.raw.end_time) ||
            !std::isfinite(r.time_uncertainty) || r.time_uncertainty<0 ||
            (b.geometry_valid && (r.state!=b.state || !std::isfinite(b.origin_yaw) ||
                !std::isfinite(b.yaw_uncertainty) || b.yaw_uncertainty<0)) ||
            (d.selected && b.geometry_valid && r.state==r.HIT && !d.obstacle && !d.ground) ||
            (d.selected && b.geometry_valid && d.generation!=record.generation) ||
            d.datum<0 || d.stamp<d.datum || d.stamp>std::llround(r.time*1e9L) ||
            ((d.match || d.hit) && !d.obstacle) ||
            (d.ground && (!d.attitude || !d.datum || d.lidar_only || !b.geometry_valid ||
                r.state!=r.HIT || !r.raw_mm)))
            throw std::invalid_argument("terrain firing identity");
    }
    const auto identity=[](double x,double y){return Point{x,y};};
    for (const auto& ray:terrain_geometry(record,identity)) {
        if (!ray.match) continue;
        const auto p=*ray.match;
        const float range=std::hypot(p.x,p.y);
        if (!(range>0 && range<=scan.range_max)) continue;
        auto& bin=ranges[std::lround((std::atan2(p.y,p.x)-scan.angle_min)/scan.angle_increment)%ranges.size()];
        if (!std::isfinite(bin) || range<bin) bin=range;
    }
    for (std::size_t i=0;i<ranges.size();++i)
        if (ranges[i]!=scan.ranges[i] && !(std::isnan(ranges[i]) && std::isnan(scan.ranges[i])))
            throw std::invalid_argument("non-matching SDK projection");
    depth::decode_frames(record,std::llround(s.raw.end_time*1e9L),identity);
}
}
