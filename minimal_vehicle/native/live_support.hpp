#pragma once

#include "terrain_evidence.hpp"
#include <unordered_map>

namespace minimal_vehicle::depth {

// Only the live channel gains these two states. Never change the paired
// stable capture or its disk-centre test. A member has already passed the
// clearance, slope and body-plane tests of at least one calibrated disk.
class LiveSupport {
    struct Member { int x,y; Time stamp; };
    std::unordered_map<unsigned,Member> members_;
    std::vector<int> coverage_;
    std::string source_;
    std::uint64_t generation_=0;
    Time datum_=0;
    static unsigned slot(int x,int y) {
        constexpr int n=Window::width;
        return ((x%n+n)%n)*n+(y%n+n)%n;
    }
public:
    template<class Message,class Outside>
    void annotate(const Window& w,const Capability& c,Message& live,Outside outside) {
        if (source_!=live.source || generation_!=live.generation || datum_!=live.datum) {
            members_.clear();
            source_=live.source;
            generation_=live.generation;
            datum_=live.datum;
        }
        if (!datum_ || live.cells.empty()) {
            members_.clear();
            return;
        }
        for (auto index:w.touched()) {
            const auto& s=w.surface(index);
            members_.erase(slot(int(std::floor(s.x/cell)),int(std::floor(s.y/cell))));
        }
        // Only cells actually inspected by C2 supported() qualify. Union
        // the certified disks with row differences instead of hashing every
        // member of every overlapping disk. This is a fixed local window.
        const auto centre=[](unsigned word){return (word>>18)==1;};
        if (std::any_of(live.cells.begin(),live.cells.end(),centre)) {
            constexpr int width=Window::width;
            const int n=int(std::ceil(c.radius/cell));
            std::vector<int> spans;
            for (int j=-n;j<=n;++j) {
                int i=n;
                while (i>=0 && std::hypot(std::max(0.,i-.5),std::max(0.,std::abs(j)-.5))*cell>c.radius)
                    --i;
                spans.push_back(i);
            }
            coverage_.assign(width*width,0);
            for (auto word:live.cells) {
                if (!centre(word)) continue;
                const int x=word&511,y=(word>>9)&511;
                for (int j=-n;j<=n;++j) {
                    const int r=spans[j+n];
                    if (r<0 || y+j<0 || y+j>=width) continue;
                    const int row=(y+j)*width;
                    ++coverage_[row+std::max(0,x-r)];
                    if (x+r+1<width) --coverage_[row+x+r+1];
                }
            }
            for (int row=0;row<width*width;row+=width)
                for (int i=1;i<width;++i) coverage_[row+i]+=coverage_[row+i-1];
            for (auto& word:live.cells) {
                const int i=word&511,j=(word>>9)&511;
                const auto code=word>>18;
                if ((code!=1 && code!=4) || i>=width || j>=width || !coverage_[j*width+i]) continue;
                const int x=live.origin_x+i,y=live.origin_y+j;
                members_[slot(x,y)]={x,y,live.stamp};
                if (code==4) word=(word&((1u<<18)-1))|(7u<<18);
            }
        }
        for (auto it=members_.begin();it!=members_.end();) {
            const auto m=it->second;
            if (m.stamp==live.stamp) {++it; continue;}
            const double x=(m.x+.5)*cell,y=(m.y+.5)*cell;
            const auto old=w.reference(live.stamp,x,y);
            bool keep=old && old->stamp==m.stamp && old->generation==generation_ &&
                old->datum==datum_ && outside(*old,x,y,w.offset());
            // A change of height at the seam must not be hidden just because
            // the two sides were measured on different frames.
            if (keep) for (auto d:{Point{cell,0,0},Point{-cell,0,0},Point{0,cell,0},Point{0,-cell,0}}) {
                const auto neighbor=w.at(live.stamp,x+d.x,y+d.y);
                if (!neighbor || neighbor->stamp!=live.stamp || !neighbor->fitted) continue;
                const double u=(old->x+neighbor->x)/2,v=(old->y+neighbor->y)/2;
                if (std::abs(old->height(u,v)-neighbor->height(u,v))+old->error+neighbor->error>
                    std::min(step_height,c.belly)) {keep=false; break;}
            }
            if (!keep) {it=members_.erase(it); continue;}
            live.cells.push_back(unsigned(m.x-live.origin_x) |
                (unsigned(m.y-live.origin_y)<<9) | (8u<<18));
            ++it;
        }
    }
};

// A hole, partial coverage or an occluding object in the field of view
// never qualifies. All four corners must lie beyond the same image edge.
struct OutsideImage {
    Projector project;
    double width,height;
    bool operator()(const Observation& old,double x,double y,double offset) const {
        unsigned mask=31;
        for (double u:{x-cell/2,x+cell/2}) for (double v:{y-cell/2,y+cell/2}) {
            auto p=project.pixel({u,v,old.height(u,v)-offset});
            if (!(std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z))) return false;
            mask&=p.z<=0 ? 16u : (p.x<-.5?1u:0u)|(p.x>=width-.5?2u:0u)|
                (p.y<-.5?4u:0u)|(p.y>=height-.5?8u:0u);
        }
        return mask!=0;
    }
};
}  // namespace minimal_vehicle::depth
