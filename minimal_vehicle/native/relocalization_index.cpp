#include "relocalization_index.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace minimal_vehicle::relocalization {
std::shared_ptr<const StableIndex> StableIndex::build(Map map,std::string identity) {
    if(map.width<=0||map.height<=0||!std::isfinite(map.resolution)||map.resolution<=0
       ||size_t(map.width)*map.height!=map.cells.size()||map.cells.size()>4000000
       ||!std::isfinite(map.origin_x)||!std::isfinite(map.origin_y)
       ||!std::isfinite(map.resolution*map.width)||!std::isfinite(map.resolution*map.height))
        throw std::invalid_argument("invalid relocalization index geometry");
    auto result=std::shared_ptr<StableIndex>(new StableIndex);
    result->map_=std::move(map);result->identity_=std::move(identity);result->initialize();return result;
}
Point StableIndex::center(int id) const {
    return {map_.origin_x+(id%map_.width+.5)*map_.resolution,
            map_.origin_y+(id/map_.width+.5)*map_.resolution};
}
void StableIndex::initialize() {
    // Cap the table on unusually fine grids. Beyond reach, queries use exact
    // geometry; truncation is an accelerator, never a changed scoring radius.
    reach_=std::min(32,int(std::ceil(std::min(cutoff_/map_.resolution,32.0)))+1);
    squared_lookup_.resize(size_t(2*reach_+1)*(2*reach_+1));
    score_lookup_.resize(squared_lookup_.size());
    for(int y=-reach_;y<=reach_;++y) for(int x=-reach_;x<=reach_;++x) {
        size_t id=(y+reach_)*(2*reach_+1)+x+reach_;
        squared_lookup_[id]=(x*x+y*y)*map_.resolution*map_.resolution;
        score_lookup_[id]=(x*x+y*y<=.8*.8?1:0)|(x*x+y*y<=1.5*1.5?2:0);
    }
    nearest_.resize(map_.cells.size());
    // Scatter only stable geometry into a truncated nearest/runner-up field.
    for(int y=0;y<map_.height;++y) for(int x=0;x<map_.width;++x) {
        if(map_.cells[y*map_.width+x]!=Cell::StableObstacle) continue;
        int obstacle=y*map_.width+x;
        for(int dy=-reach_;dy<=reach_;++dy) for(int dx=-reach_;dx<=reach_;++dx) {
            int qx=x+dx,qy=y+dy;
            if(qx<0||qy<0||qx>=map_.width||qy>=map_.height) continue;
            double d=squared_lookup_[(dy+reach_)*(2*reach_+1)+dx+reach_];
            if(d>std::pow(cutoff_+std::sqrt(2.0)*map_.resolution,2)) continue;
            auto &n=nearest_[qy*map_.width+qx];
            auto distance=[&](int id) {if(id<0)return std::numeric_limits<double>::infinity();
                int ax=id%map_.width-qx,ay=id/map_.width-qy;return (ax*ax+ay*ay)*map_.resolution*map_.resolution;};
            if(d<distance(n.first)||(d==distance(n.first)&&obstacle<n.first)) {n.second=n.first;n.first=obstacle;}
            else if(d<distance(n.second)||(d==distance(n.second)&&obstacle<n.second)) n.second=obstacle;
        }
    }
    build_integral();
}

// One summed-area table answers exact OR queries at every search resolution.
// Padding row and column let boxes touching the map edge use the same formula.
void StableIndex::build_integral() {
    const int stride=map_.width+1;
    integral_.resize(size_t(stride)*(map_.height+1));
    for(int y=0;y<map_.height;++y) {
        int row=0;
        for(int x=0;x<map_.width;++x) {
            row+=map_.cells[y*map_.width+x]==Cell::StableObstacle;
            integral_[(y+1)*stride+x+1]=integral_[y*stride+x+1]+row;
        }
    }
}

void StableIndex::update_cell(int x,int y) {
    Neighbors n;double first=std::numeric_limits<double>::infinity(),second=first;
    for(int qy=std::max(0,y-reach_);qy<=std::min(map_.height-1,y+reach_);++qy)
        for(int qx=std::max(0,x-reach_);qx<=std::min(map_.width-1,x+reach_);++qx) {
            int id=qy*map_.width+qx;
            if(map_.cells[id]!=Cell::StableObstacle) continue;
            int dx=qx-x,dy=qy-y;double d=squared_lookup_[(dy+reach_)*(2*reach_+1)+dx+reach_];
            if(d>std::pow(cutoff_+std::sqrt(2.0)*map_.resolution,2)) continue;
            if(d<first||(d==first&&id<n.first)) {second=first;n.second=n.first;first=d;n.first=id;}
            else if(d<second||(d==second&&id<n.second)) {second=d;n.second=id;}
        }
    nearest_[y*map_.width+x]=n;
}
std::shared_ptr<const StableIndex> StableIndex::updated(const Map &map,const std::string &identity) const {
    if(identity!=identity_||map.width!=map_.width||map.height!=map_.height
       ||map.resolution!=map_.resolution||map.origin_x!=map_.origin_x||map.origin_y!=map_.origin_y
       ||map.cells.size()!=map_.cells.size()) return build(map,identity);
    std::vector<int> changes;
    for(size_t i=0;i<map.cells.size();++i)
        if((map.cells[i]==Cell::StableObstacle)!=(map_.cells[i]==Cell::StableObstacle)) changes.push_back(int(i));
    if(changes.empty()) return shared_from_this();
    auto next=std::shared_ptr<StableIndex>(new StableIndex(*this));next->map_=map;
    next->build_integral();
    std::vector<unsigned char> dirty(map.cells.size());
    for(int id:changes) {
        int x=id%map.width,y=id/map.width;
        for(int qy=std::max(0,y-reach_);qy<=std::min(map.height-1,y+reach_);++qy)
            for(int qx=std::max(0,x-reach_);qx<=std::min(map.width-1,x+reach_);++qx) dirty[qy*map.width+qx]=1;
    }
    for(size_t id=0;id<dirty.size();++id) if(dirty[id]) next->update_cell(int(id)%map.width,int(id)/map.width);
    return next;
}
unsigned char StableIndex::upper(int x0,int y0,int x1,int y1) const {
    x0=std::max(x0,0);
    y0=std::max(y0,0);
    x1=std::min(x1,map_.width-1);
    y1=std::min(y1,map_.height-1);
    if(x0>x1||y0>y1) return 0;
    const int stride=map_.width+1;
    const auto *top=integral_.data()+y0*stride;
    const auto *bottom=integral_.data()+(y1+1)*stride;
    return bottom[x1+1]-bottom[x0]!=top[x1+1]-top[x0];
}
double StableIndex::truncated_distance(int x,int y) const {
    if(x<0||y<0||x>=map_.width||y>=map_.height) return cutoff_;
    int id=nearest_[y*map_.width+x].first;
    if(id<0) return cutoff_;
    auto p=center(id),q=center(y*map_.width+x);return std::min(cutoff_,std::hypot(p.x-q.x,p.y-q.y));
}
std::optional<Point> StableIndex::nearest(Point p,double radius) const {
    int x=int(std::floor((p.x-map_.origin_x)/map_.resolution)),y=int(std::floor((p.y-map_.origin_y)/map_.resolution));
    double best=radius*radius;std::optional<Point> result;
    if(x>=0&&y>=0&&x<map_.width&&y<map_.height) {
        const auto &n=nearest_[y*map_.width+x];auto c=center(y*map_.width+x);
        double shift=std::hypot(p.x-c.x,p.y-c.y);
        if(n.first>=0) {
            auto a=center(n.first);double da=std::hypot(a.x-c.x,a.y-c.y);
            // A runner-up gap proves the cached neighbor remains exact between
            // cell centers. Otherwise inspect the original scoring neighborhood.
            double db=std::min(cutoff_+std::sqrt(2.0)*map_.resolution,reach_*map_.resolution);
            if(n.second>=0) db=std::min(db,std::hypot(center(n.second).x-c.x,center(n.second).y-c.y));
            if(db-da>2*shift+1e-12) {
                if(p.x==c.x&&p.y==c.y&&(radius==.8*map_.resolution||radius==1.5*map_.resolution)) {
                    int dx=n.first%map_.width-x,dy=n.first/map_.width-y;
                    unsigned char bit=radius==.8*map_.resolution?1:2;
                    return score_lookup_[(dy+reach_)*(2*reach_+1)+dx+reach_]&bit?std::optional<Point>(a):std::nullopt;
                }
                double d=(a.x-p.x)*(a.x-p.x)+(a.y-p.y)*(a.y-p.y);
                if(d<=best) return a;
                return {};
            }
        }
    }
    for(int qy=std::max(0,int(std::floor((p.y-radius-map_.origin_y)/map_.resolution)));
        qy<=std::min(map_.height-1,int(std::floor((p.y+radius-map_.origin_y)/map_.resolution)));++qy)
        for(int qx=std::max(0,int(std::floor((p.x-radius-map_.origin_x)/map_.resolution)));
            qx<=std::min(map_.width-1,int(std::floor((p.x+radius-map_.origin_x)/map_.resolution)));++qx) {
            int id=qy*map_.width+qx;if(map_.cells[id]!=Cell::StableObstacle) continue;
            auto q=center(id);double d=(p.x-q.x)*(p.x-q.x)+(p.y-q.y)*(p.y-q.y);
            if(d<=best) {best=d;result=q;}
        }
    return result;
}
}
