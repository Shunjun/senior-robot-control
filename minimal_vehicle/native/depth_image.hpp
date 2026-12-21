#pragma once
#include "depth_surface.hpp"
#include <cmath>
#include <cstring>

namespace minimal_vehicle::depth {
// Rectified optical depth. The caller matches CameraInfo and the optical frame.
inline std::vector<Point> decode(Camera c,Pose mount,Pose body,
        const std::vector<std::uint8_t>& bytes,std::uint32_t width,std::uint32_t height,
        std::uint32_t stride,bool big_endian,bool millimetres) {
    const unsigned n=millimetres?2:4;
    if(!width || !height || width>stride/n || bytes.size()!=std::uint64_t(stride)*height ||
       !(c.fx>0 && c.fy>0) || !std::isfinite(c.fx) || !std::isfinite(c.fy) ||
       !std::isfinite(c.cx) || !std::isfinite(c.cy)) return {};
    const Projector project(c,mount,body);
    std::vector<Point> points;
    points.reserve(std::size_t(width)*height);
    for(std::size_t v=0;v<height;++v) {
        auto row=bytes.data()+v*stride;
        for(std::size_t u=0;u<width;++u) {
            auto p=row+u*n;
            std::uint32_t bits=0;
            for(unsigned i=0;i<n;++i) bits=(bits<<8)|p[big_endian?i:n-1-i];
            double z=bits*.001;
            if(!millimetres) {
                float value;
                std::memcpy(&value,&bits,sizeof(value));
                z=value;
            }
            if(z>0 && std::isfinite(z)) points.push_back(project(u,v,z));
        }
    }
    return points;
}
}
