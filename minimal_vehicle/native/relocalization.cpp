#include "relocalization.hpp"
#include "relocalization_index.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <set>
#include <tuple>

namespace minimal_vehicle::relocalization {
namespace {
constexpr double pi=3.14159265358979323846;
constexpr double max_range_cells=1e7;
bool same_pose(Pose a,Pose b) { return a.x==b.x&&a.y==b.y&&a.yaw==b.yaw; }
bool finite(Pose p) { return std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.yaw); }
double angle(double a) { return std::remainder(a,2*pi); }
Point transform(Pose p,Point q) { return {p.x+cos(p.yaw)*q.x-sin(p.yaw)*q.y,p.y+sin(p.yaw)*q.x+cos(p.yaw)*q.y}; }
Pose relative(Pose a,Pose b) { double x=b.x-a.x,y=b.y-a.y; return {cos(a.yaw)*x+sin(a.yaw)*y,-sin(a.yaw)*x+cos(a.yaw)*y,angle(b.yaw-a.yaw)}; }
Pose compose(Pose a,Pose b) { auto p=transform(a,{b.x,b.y});return {p.x,p.y,angle(a.yaw+b.yaw)}; }
}
Matcher::Matcher(Map map, Config config, std::optional<Seed> seed,std::optional<Pose> prior)
    :Matcher(StableIndex::build(std::move(map),""),config,seed,prior) {}
Matcher::Matcher(std::shared_ptr<const StableIndex> index,Config config,
                 std::optional<Seed> seed,std::optional<Pose> prior)
    :index_(std::move(index)),map_(index_->map()),config_(config),seed_(seed),trusted_prior_(prior) {
    valid_=map_.width>0&&map_.height>0&&std::isfinite(map_.resolution)&&map_.resolution>0
        &&std::isfinite(map_.origin_x)&&std::isfinite(map_.origin_y)
        &&size_t(map_.width)*size_t(map_.height)==map_.cells.size()
        &&map_.cells.size()<=config_.max_map_cells&&config_.yaw_bins>0&&config_.yaw_bins<=4096
        &&std::isfinite(map_.width*map_.resolution)&&std::isfinite(map_.height*map_.resolution)
        &&std::isfinite(map_.origin_x+map_.width*map_.resolution)
        &&std::isfinite(map_.origin_y+map_.height*map_.resolution)
        &&config_.min_score>0&&config_.min_score<=1&&config_.min_separation>0&&config_.min_separation<=1
        &&std::isfinite(config_.distinct_distance)&&std::isfinite(config_.distinct_yaw)
        &&config_.distinct_distance>0&&config_.distinct_yaw>0&&config_.min_support>0
        &&config_.max_points>=config_.min_support;
    if(seed_) valid_=valid_&&finite(seed_->pose)&&std::isfinite(seed_->radius)&&seed_->radius>=0
        &&std::isfinite(seed_->yaw_radius)&&seed_->yaw_radius>=0;
    if(trusted_prior_) valid_=valid_&&finite(*trusted_prior_);
}
void Matcher::append_sweep(const Frame &f) {
    Sweep sweep;Pose delta=relative(frames_.front().odom,f.odom);
    for(auto p:f.hits) {
        auto q=transform(delta,p);sweep.hits.push_back(q);sweep.lengths.push_back(std::hypot(q.x,q.y));
    }
    std::vector<size_t> angular(sweep.hits.size());std::vector<double> angles;
    for(size_t i=0;i<angular.size();++i) {
        angular[i]=i;angles.push_back(atan2(sweep.hits[i].y,sweep.hits[i].x));
    }
    std::sort(angular.begin(),angular.end(),[&](size_t a,size_t b) {
        return angles[a]<angles[b];
    });
    // Angular subdivision and farthest-first ordering front-load likely
    // misses. The bound still credits every unvisited endpoint as a hit.
    std::queue<std::pair<size_t,size_t>> intervals;intervals.push({0,angular.size()});
    while(!intervals.empty()) {
        auto [a,b]=intervals.front();intervals.pop();if(a==b) continue;
        size_t mid=a+(b-a)/2;sweep.order.push_back(angular[mid]);
        intervals.push({a,mid});intervals.push({mid+1,b});
    }
    auto angular_order=std::move(sweep.order);std::vector<unsigned char> selected(angular.size());
    std::vector<double> spatial_distance(angular.size(),std::numeric_limits<double>::infinity());
    size_t cursor=0;
    for(size_t k=0;k<std::min(size_t(90),angular.size());++k) {
        size_t chosen=0;
        if(k%2==0) {
            while(selected[angular_order[cursor]]) ++cursor;
            chosen=angular_order[cursor++];
        } else {
            double farthest=-1;
            for(size_t i=0;i<angular.size();++i) if(!selected[i]&&spatial_distance[i]>farthest) {
                farthest=spatial_distance[i];chosen=i;
            }
        }
        selected[chosen]=1;sweep.order.push_back(chosen);
        for(size_t i=0;i<angular.size();++i) {
            double dx=sweep.hits[i].x-sweep.hits[chosen].x,dy=sweep.hits[i].y-sweep.hits[chosen].y;
            spatial_distance[i]=std::min(spatial_distance[i],dx*dx+dy*dy);
        }
    }
    for(size_t i:angular_order) if(!selected[i]) sweep.order.push_back(i);
    sweeps_.push_back(std::move(sweep));
}
const std::vector<Point>& Matcher::rotated(const Sweep &sweep,double yaw) const {
    auto found=sweep.rotations.find(yaw);if(found!=sweep.rotations.end()) return found->second;
    // At most 32 yaw vectors per sweep; no unbounded cross-attempt cache.
    if(sweep.rotations.size()>=32) sweep.rotations.clear();
    std::vector<Point> points;points.reserve(sweep.hits.size());double c=cos(yaw),s=sin(yaw);
    for(auto p:sweep.hits) points.push_back({c*p.x-s*p.y,s*p.x+c*p.y});
    return sweep.rotations.emplace(yaw,std::move(points)).first->second;
}
double Matcher::bound(Region &r,double floor) const {
    size_t count=0;for(const auto &s:sweeps_) count+=s.hits.size();
    double sum=0;size_t checked=0;
    for(size_t k=0;k<sweeps_.size();++k) {
        const auto &s=sweeps_[k];
        if(k<r.frame_bounds.size()) {sum+=r.frame_bounds[k];checked+=s.hits.size();continue;}
        const auto &points=rotated(s,r.center.yaw);
        const double chord=2*sin(std::min(r.da,pi)/2);
        const double res=map_.resolution;
        // Score against cell centers, not cell extents. Expand outwards for
        // roundoff before rounding the inclusive center indices.
        const double scale=std::max({std::abs(map_.origin_x),std::abs(map_.origin_y),
                                     std::abs(r.center.x),std::abs(r.center.y)});
        const double pad=64*std::numeric_limits<double>::epsilon()*(scale+max_range_cells*res);
        const double ex=r.dx+.8*res+pad,ey=r.dy+.8*res+pad;
        size_t subtotal=0;
        for(size_t i:s.order) {
            auto p=points[i];
            const double arc=s.lengths[i]*chord;
            const double x=r.center.x+p.x-map_.origin_x;
            const double y=r.center.y+p.y-map_.origin_y;
            subtotal+=index_->upper(int(std::ceil((x-ex-arc)/res-.5)),
                                    int(std::ceil((y-ey-arc)/res-.5)),
                                    int(std::floor((x+ex+arc)/res-.5)),
                                    int(std::floor((y+ey+arc)/res-.5)));
            ++checked;
            const double possible=sum+subtotal+count-checked;
            if(possible+1e-12<floor*count) return possible/count;
        }
        sum+=subtotal;r.frame_bounds.push_back(subtotal);
    }
    return sum/count;
}
bool Matcher::supported(const Region &r) const {
    if(!r.candidate||r.frame_fits.size()!=sweeps_.size()) return false;
    const auto &pose=*r.candidate;
    if(!finite(pose)||pose.x<map_.origin_x||pose.y<map_.origin_y
       ||pose.x>map_.origin_x+map_.width*map_.resolution
       ||pose.y>map_.origin_y+map_.height*map_.resolution) return false;
    if(seed_&&(std::abs(pose.x-seed_->pose.x)>seed_->radius
               ||std::abs(pose.y-seed_->pose.y)>seed_->radius
               ||std::abs(angle(pose.yaw-seed_->pose.yaw))>seed_->yaw_radius)) return false;
    return std::all_of(r.frame_fits.begin(),r.frame_fits.end(),[&](const Fit &f) {
        return f.score>=config_.min_score&&f.support>=config_.min_support;
    });
}

Matcher::Fit Matcher::aggregate(const std::vector<Fit> &fits) const {
    Fit result;double squared=0;size_t total=0;
    for(size_t i=0;i<fits.size();++i) {
        result.support+=fits[i].support;total+=sweeps_[i].hits.size();
        if(fits[i].support) squared+=fits[i].residual*fits[i].residual*fits[i].support;
    }
    result.score=total?double(result.support)/total:0;
    result.residual=result.support?std::sqrt(squared/result.support):std::numeric_limits<double>::infinity();
    return result;
}
Matcher::Fit Matcher::fit_region(Region &r,const std::vector<Point> &all,size_t &work,
                                const std::function<bool()> &cancelled) const {
    if(!r.candidate) {
        const auto fit=refine(r.center,all,work,cancelled);
        r.candidate=fit.pose;
        // refine scored every endpoint at this exact pose.
        if(sweeps_.size()==1) r.frame_fits.push_back(fit);
    } else {
        // Only an unchanged pose may reuse the old per-sweep statistics.
        const Pose previous=*r.candidate;
        const auto proposal=refine(previous,sweeps_.back().hits,work,cancelled);
        if(std::hypot(proposal.pose.x-previous.x,proposal.pose.y-previous.y)>1e-12
           ||std::abs(angle(proposal.pose.yaw-previous.yaw))>1e-12) {
            auto fit=refine(proposal.pose,all,work,cancelled);
            if(!same_pose(fit.pose,previous)) {
                r.candidate=fit.pose;
                r.frame_fits.clear();
            }
        }
        // A skipped representative can have gaps. Never put the latest
        // sweep in an older slot, even when both poses are exactly equal.
        if(r.frame_fits.size()+1==sweeps_.size()&&same_pose(*r.candidate,proposal.pose))
            r.frame_fits.push_back(proposal);
    }
    while(r.frame_fits.size()<sweeps_.size()) {
        if(work>=config_.max_nodes||(cancelled&&cancelled())) break;
        ++work;
        r.frame_fits.push_back(evaluate(*r.candidate,sweeps_[r.frame_fits.size()].hits));
    }
    auto fit=aggregate(r.frame_fits);fit.pose=*r.candidate;return fit;
}
Matcher::Fit Matcher::evaluate(Pose pose,const std::vector<Point> &hits) const {
    Fit fit; fit.pose=pose; double squared=0;
    for(auto p:hits) {
        auto q=transform(pose,p);auto target=index_->nearest(q,0.8*map_.resolution);
        if(!target) continue;
        ++fit.support; squared+=std::pow(q.x-target->x,2)+std::pow(q.y-target->y,2);
    }
    fit.score=double(fit.support)/hits.size();
    fit.residual=fit.support?std::sqrt(squared/fit.support):std::numeric_limits<double>::infinity();
    return fit;
}
Matcher::Fit Matcher::refine(Pose pose,const std::vector<Point> &hits,std::size_t &work,
                             const std::function<bool()> &cancelled) const {
    Fit best=evaluate(pose,hits);
    // Point-to-occupied-center SE2 least squares, repeated nearest assignments.
    // Every candidate basin, including competing basins, uses the same fitter.
    for(int iteration=0;iteration<6;++iteration) {
        if(work>=config_.max_nodes||(cancelled&&cancelled())) break;
        ++work;
        std::vector<std::pair<Point,Point>> pairs;
        pairs.reserve(hits.size());
        Point a{},b{};
        for(auto p:hits) {
            auto target=index_->nearest(transform(pose,p),1.5*map_.resolution);
            if(!target) continue;
            pairs.push_back({p,*target});a.x+=p.x;a.y+=p.y;b.x+=target->x;b.y+=target->y;
        }
        if(pairs.size()<config_.min_support) break;
        a.x/=pairs.size();a.y/=pairs.size();b.x/=pairs.size();b.y/=pairs.size();
        double dot=0,cross=0;
        for(auto pair:pairs) {
            Point p{pair.first.x-a.x,pair.first.y-a.y},q{pair.second.x-b.x,pair.second.y-b.y};
            dot+=p.x*q.x+p.y*q.y;cross+=p.x*q.y-p.y*q.x;
        }
        double yaw=atan2(cross,dot);
        Pose previous=pose;
        pose={b.x-cos(yaw)*a.x+sin(yaw)*a.y,b.y-sin(yaw)*a.x-cos(yaw)*a.y,yaw};
        auto fit=evaluate(pose,hits);
        if(fit.score>best.score||(fit.score==best.score&&fit.residual<best.residual)) best=fit;
        if(std::hypot(pose.x-previous.x,pose.y-previous.y)<1e-12
           &&std::abs(angle(pose.yaw-previous.yaw))<1e-12) break;
    }
    return best;
}
std::vector<Matcher::Region> Matcher::roots() const {
    std::vector<Region> roots;
    double x0=map_.origin_x,y0=map_.origin_y;
    double x1=x0+map_.width*map_.resolution,y1=y0+map_.height*map_.resolution;
    if(seed_) {
        x0=std::max(x0,seed_->pose.x-seed_->radius);x1=std::min(x1,seed_->pose.x+seed_->radius);
        y0=std::max(y0,seed_->pose.y-seed_->radius);y1=std::min(y1,seed_->pose.y+seed_->radius);
    }
    if(x0>x1||y0>y1) return roots;
    double start=seed_?seed_->pose.yaw-seed_->yaw_radius:-pi;
    double extent=seed_?std::min(2*seed_->yaw_radius,2*pi):2*pi;
    int bins=std::max(1,int(std::ceil(extent/(2*pi/config_.yaw_bins))));
    auto append=[&](double ax,double ay,double bx,double by) {
        if(ax>bx||ay>by) return;
        for(int k=0;k<bins;++k) roots.push_back({{ax+(bx-ax)/2,ay+(by-ay)/2,start+extent*(k+0.5)/bins},
                                             (bx-ax)/2,(by-ay)/2,extent/(2*bins),0,{},{},{}});
    };
    if(!seed_&&trusted_prior_&&trusted_prior_->x>=x0&&trusted_prior_->x<=x1
       &&trusted_prior_->y>=y0&&trusted_prior_->y<=y1) {
        double ax=std::max(x0,trusted_prior_->x-1),bx=std::min(x1,trusted_prior_->x+1);
        double ay=std::max(y0,trusted_prior_->y-1),by=std::min(y1,trusted_prior_->y+1);
        // Cover the prior neighborhood first, with ALL yaw intervals. The four
        // complementary rectangles retain full-map competition and relocation.
        append(ax,ay,bx,by);append(x0,y0,ax,y1);append(bx,y0,x1,y1);
        append(ax,y0,bx,ay);append(ax,by,bx,y1);
    } else append(x0,y0,x1,y1);
    return roots;
}
Matcher::Exploration Matcher::explore(const std::vector<Point> &hits,double max_range,
                                      const std::function<bool()> &cancelled) const {
    Exploration result;
    auto higher=[&](const Region&a,const Region&b){
        if(a.bound!=b.bound) return a.bound<b.bound;
        if(!trusted_prior_||seed_) return false;
        return std::hypot(a.center.x-trusted_prior_->x,a.center.y-trusted_prior_->y)
             > std::hypot(b.center.x-trusted_prior_->x,b.center.y-trusted_prior_->y);
    };
    std::priority_queue<Region,std::vector<Region>,decltype(higher)> queue(higher);
    size_t work=0;
    bool exhausted=false;
    auto &best=result.best;
    best.residual=std::numeric_limits<double>::infinity();
    const auto threshold=[&] {
        // Even with a custom margin, retain every region capable of passing
        // this sweep. It could win after additional independent observations.
        return std::min(config_.min_score,
                        std::max(config_.min_score,best.score)-config_.min_separation);
    };
    // Nearby seeds can share a numerical search, never a bound or point fit.
    // Bins are smaller than a distinct hypothesis even with custom thresholds.
    const double xy_step=std::min(map_.resolution,.25*config_.distinct_distance);
    const double yaw_step=std::min(.25*config_.distinct_yaw,
                                   map_.resolution/std::max(max_range,map_.resolution));
    std::set<std::tuple<double,double,double>> fitted;
    auto admit=[&](Region r) {
        if(work>=config_.max_nodes) {exhausted=true;return;}
        ++work;
        const double floor=threshold();
        r.bound=bound(r,floor);
        if(r.bound+1e-12>=floor) queue.push(std::move(r));
        else result.discarded_upper=std::max(result.discarded_upper,r.bound);
    };
    // Reuse every surviving first-sweep region, including unresolved rivals.
    // All subsequent points are aligned into that same anchor frame.
    const auto initial=regions_.empty()?roots():std::vector<Region>{};
    for(const auto &r:regions_.empty()?initial:regions_) {
        if(cancelled&&cancelled()) {result.status=Status::Cancelled;result.nodes=work;return result;}
        admit(r);
    }
    while(!queue.empty()&&!exhausted) {
        if(cancelled&&cancelled()) {result.status=Status::Cancelled;result.nodes=work;return result;}
        auto r=queue.top();queue.pop();
        if(r.bound+1e-12<threshold()) {
            result.discarded_upper=std::max(result.discarded_upper,r.bound);continue;
        }
        double angular=max_range*r.da;
        if(std::max({r.dx,r.dy,angular})<=0.25*map_.resolution) {
            const auto key=std::make_tuple(std::floor((r.center.x-map_.origin_x)/xy_step),
                                           std::floor((r.center.y-map_.origin_y)/xy_step),
                                           std::floor(r.center.yaw/yaw_step));
            // The queue visits the most promising representative first.
            // A weaker box can still veto confirmation, so retain it even
            // when it cannot improve the incumbent or shares a fitted seed.
            if(r.bound+1e-12<std::max(config_.min_score,best.score)||fitted.count(key)) {
                result.survivors.push_back(std::move(r));
                continue;
            }
            auto fit=fit_region(r,hits,work,cancelled);
            if(work>=config_.max_nodes) {exhausted=true;break;}
            if(supported(r)) {
                if(std::hypot(fit.pose.x-r.center.x,fit.pose.y-r.center.y)<xy_step
                   &&std::abs(angle(fit.pose.yaw-r.center.yaw))<yaw_step)
                    fitted.insert(key);
                if(fit.score>best.score||(fit.score==best.score&&fit.residual<best.residual))
                    best=fit;
            }
            result.survivors.push_back(std::move(r));
            continue;
        }
        Region left=r,right=r;
        left.frame_bounds.clear();right.frame_bounds.clear();
        left.candidate.reset();right.candidate.reset();left.frame_fits.clear();right.frame_fits.clear();
        if(r.dx>=r.dy&&r.dx>=angular) {left.dx=right.dx=r.dx/2;left.center.x-=left.dx;right.center.x+=right.dx;}
        else if(r.dy>=angular) {left.dy=right.dy=r.dy/2;left.center.y-=left.dy;right.center.y+=right.dy;}
        else {left.da=right.da=r.da/2;left.center.yaw-=left.da;right.center.yaw+=right.da;}
        admit(left);admit(right);
    }
    result.nodes=work;
    if(cancelled&&cancelled()) {result.status=Status::Cancelled;return result;}
    if(exhausted) {result.status=Status::BudgetExceeded;return result;}
    return result;
}
Result Matcher::search(const Frame &current,const std::function<bool()> &cancelled) {
    Result result; const Pose anchor=frames_.front().odom;
    std::vector<Point> hits;double max_range=0;
    for(const auto &s:sweeps_) for(size_t i=0;i<s.hits.size();++i) {
        auto p=s.hits[i];
        if(!std::isfinite(p.x)||!std::isfinite(p.y)) {result.status=Status::InvalidInput;return result;}
        hits.push_back(p);max_range=std::max(max_range,s.lengths[i]);
    }
    if(max_range/map_.resolution>max_range_cells) {result.status=Status::InvalidInput;return result;}
    // Latch even a single cancellation poll inside a nested refinement.
    bool stopped=false;
    auto exploration=explore(hits,max_range,[&] {
        if(!stopped&&cancelled) stopped=cancelled();
        return stopped;
    });
    result.nodes=exploration.nodes;
    if(exploration.status==Status::Cancelled||exploration.status==Status::BudgetExceeded) {
        result.status=exploration.status;return result;
    }
    auto best=exploration.best;auto survivors=std::move(exploration.survivors);
    result.score=best.score;result.support=best.support;result.residual=best.residual;
    result.candidate=compose(best.pose,relative(anchor,current.odom));
    // Preserve the upper bounds of dynamically pruned work in the reported
    // margin as well. Pruning must not manufacture an inflated separation.
    double competitor=exploration.discarded_upper;
    for(const auto &r:survivors) {
        // Unresolved continuous poses inside a leaf retain their upper bound.
        // ICP convergence alone never eliminates a rival.
        if(std::hypot(r.center.x-best.pose.x,r.center.y-best.pose.y)+std::hypot(r.dx,r.dy)>=config_.distinct_distance
           ||std::abs(angle(r.center.yaw-best.pose.yaw))+r.da>=config_.distinct_yaw)
            competitor=std::max(competitor,r.bound);
    }
    result.separation=best.score-competitor;
    if(best.score<config_.min_score||best.support<config_.min_support) return result;
    regions_=std::move(survivors);
    result.frames=frames_.size();
    if(result.separation+1e-12<config_.min_separation) {result.status=Status::Ambiguous;return result;}
    // explore accepted this candidate only after exact full-point per-sweep
    // validation. Unchanged-pose memo entries already contain those checks.
    result.status=result.frames==3?Status::Confirmed:Status::Confirming;
    return result;
}
Result Matcher::add(const Frame &f,const std::function<bool()> &cancelled) {
    if(!valid_||!finite(f.odom)||!std::isfinite(f.timestamp)||f.hits.size()<config_.min_support
       ||f.hits.size()>config_.max_points) {frames_.clear();regions_.clear();sweeps_.clear();Result r; r.status=Status::InvalidInput;return r;}
    for(auto p:f.hits) if(!std::isfinite(p.x)||!std::isfinite(p.y)) {
        frames_.clear();regions_.clear();sweeps_.clear();Result r; r.status=Status::InvalidInput;return r;
    }
    if(seen_&&(f.id<=last_id_||f.timestamp<=last_time_)) {
        Result r; r.frames=frames_.size(); return r;
    }
    seen_=true; last_id_=f.id; last_time_=f.timestamp;
    if(frames_.size()==3) {frames_.clear();regions_.clear();sweeps_.clear();}
    frames_.push_back(f);append_sweep(f);
    Result result=search(f,cancelled);
    if(result.status!=Status::Confirming&&result.status!=Status::Confirmed&&result.status!=Status::Ambiguous) {
        frames_.clear();regions_.clear();sweeps_.clear();
    }
    return result;
}
}
