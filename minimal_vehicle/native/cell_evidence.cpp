#include "cell_evidence.hpp"
#include "runtime_codec.hpp"

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>

namespace minimal_vehicle::native {
namespace {
struct CellOrder {
    bool operator()(Cell a, Cell b) const noexcept { return a.x < b.x || (a.x == b.x && a.y < b.y); }
};
using Cells = std::set<Cell, CellOrder>;
using Masks = std::map<Cell, FreeMask, CellOrder>;

struct Transform {
    Transform() : p{{0,0},0}, c(1), s(0) {}
    template<class A> void runtime_fields(A& a) { a(p.translation,p.yaw,c,s); }
    explicit Transform(AnchorPose2D p) : p(p), c(std::cos(p.yaw)), s(std::sin(p.yaw)) {}
    Point apply(Point a) const { return {p.translation.x + c * a.x - s * a.y, p.translation.y + s * a.x + c * a.y}; }
    Point inverse(Point a) const {
        const auto x = a.x - p.translation.x, y = a.y - p.translation.y;
        return {c * x + s * y, -s * x + c * y};
    }
    AnchorPose2D p;
    double c, s;
};

double distance(Point a, Point b) { return std::hypot(a.x - b.x, a.y - b.y); }
bool same_pose(AnchorPose2D a, AnchorPose2D b) {
    return a.translation.x == b.translation.x && a.translation.y == b.translation.y && a.yaw == b.yaw;
}
std::int64_t tile_axis(std::int64_t value) { return value / free_tile_side - (value % free_tile_side < 0); }
Masks masks_of(const std::vector<Cell>& cells) {
    Masks result;
    for (auto cell : cells) {
        const Cell tile{tile_axis(cell.x), tile_axis(cell.y)};
        const auto bit = (cell.y - tile.y * free_tile_side) * free_tile_side + cell.x - tile.x * free_tile_side;
        result[tile][bit / 8] |= static_cast<std::uint8_t>(1u << (bit % 8));
    }
    return result;
}

struct View {
    Point origin;
    Point point;
    double error;
    template<class A> void runtime_fields(A& a) { a(origin,point,error); }
};

double error_at(const GeometryProfile& p, double range, const GeometryBeam& beam) {
    // Position already accounts for yaw, lever arm and motion over the beam.
    if (beam.position_error_m) return p.range_sigma_m + *beam.position_error_m;
    //Compatible Historical scans have only the profile motion estimate.
    constexpr double pi = 3.14159265358979323846;
    return p.range_sigma_m + p.odom_translation_error_m
        + 2 * range * std::sin(std::min(pi, p.odom_yaw_error_rad) / 2) + p.max_scan_distortion_m;
}

bool distinct_views(const View& a, const View& b) {
    const double ra = distance(a.origin, a.point), rb = distance(b.origin, b.point);
    if (ra <= a.error || rb <= b.error || distance(a.origin, b.origin) <= a.error + b.error) return false;
    const auto ax = a.origin.x - a.point.x, ay = a.origin.y - a.point.y;
    const auto bx = b.origin.x - b.point.x, by = b.origin.y - b.point.y;
    const double angle = std::abs(std::atan2(ax * by - ay * bx, ax * bx + ay * by));
    // Same physical error envelope as GeometryTracker; no new tunable angle.
    return angle > std::asin(a.error / ra) + std::asin(b.error / rb);
}

struct ViewRun {
    std::optional<View> sample;
    std::uint64_t first_stamp = 0;
    std::size_t count = 0;

    template<class A> void runtime_fields(A& a) { a(sample,first_stamp,count); }

};

struct CandidateCell {
    std::string anchor;
    Cell local_cell;
    Point local_point;
    Point odom_point;
    Cell display_cell;
    std::shared_ptr<const Transform> odom_anchor;
    std::optional<View> first_view;
    ViewRun run;
    bool confirmed = false;
    std::uint64_t last_hit = 0;
    struct Hit {
        std::uint64_t frame;
        Point point;
        template<class A> void runtime_fields(A& a) { a(frame, point); }
    };
    Point tangent{};
    std::vector<Hit> hits{};
    // Half points. All candidates are settled at the committed frame frontier.
    int units = 0;
    bool crossed = false;
    template<class A> void runtime_fields(A& a) {
        a(anchor, local_cell, local_point, odom_point, display_cell, odom_anchor, first_view,
          run, confirmed, last_hit, tangent, hits);
    }
};
struct Candidate {
    std::vector<CandidateCell> cells;
    std::map<std::string, std::string> support_ids;
    std::size_t missing_frames = 0;
    template<class A> void runtime_fields(A& a) { a(cells,support_ids,missing_frames); }
};
using Candidates = std::map<std::uint64_t, Candidate>;

Point unit(Point p) {
    const auto length = std::hypot(p.x, p.y);
    return length > 1e-9 ? Point{p.x / length, p.y / length} : Point{};
}
double dot(Point a, Point b) { return a.x * b.x + a.y * b.y; }
Point difference(Point a, Point b) { return {a.x - b.x, a.y - b.y}; }
struct RayErrors {
    double radial, lateral;
};
RayErrors ray_errors(const GeometryProfile& profile, double range) {
    const double yaw = std::min(3.14159265358979323846, profile.odom_yaw_error_rad);
    const double motion = profile.odom_translation_error_m + profile.max_scan_distortion_m;
    return {profile.range_sigma_m + motion + range * (1 - std::cos(yaw)),
            motion + range * std::sin(std::min(1.57079632679489661923, yaw))};
}

// Range noise acts along the measured ray. Pose/yaw uncertainty also spreads
// across it; neither term is silently treated as isotropic range inflation.
bool same_surface(Point point, Point reference, Point origin, Point tangent,
                  Point previous_tangent, const GeometryProfile& profile) {
    if (std::abs(dot(tangent, previous_tangent)) < .9) return false;
    const auto ray = difference(point, origin);
    const auto direction = unit(ray), delta = difference(point, reference);
    const auto [radial, lateral] = ray_errors(profile, std::hypot(ray.x, ray.y));
    return std::abs(dot(delta, direction)) <= std::min(2 * radial, profile.stable_residual_m)
        && std::abs(direction.x * delta.y - direction.y * delta.x) <= std::min(2 * lateral, profile.stable_residual_m);
}

enum class SurfaceObservation { incompatible, pending, ready };

SurfaceObservation observe_surface(CandidateCell& cell, Point point, Point origin, Point tangent,
                                   const GeometryProfile& profile, std::uint64_t frame, bool scored) {
    auto& hits = cell.hits;
    hits.erase(std::remove_if(hits.begin(), hits.end(), [&](const auto& hit) {
        return frame - hit.frame >= 5;
    }), hits.end());
    // Two returns can each fit the original endpoint but disagree with
    // one another. Preserve the geometric check independently of scoring.
    for (const auto& hit : hits)
        if (!same_surface(point, hit.point, origin, tangent, cell.tangent, profile))
            return SurfaceObservation::incompatible;
    if (hits.empty() || hits.back().frame != frame) hits.push_back({frame, point});
    //Compatible Only old journals qualify by the number of recent hits.
    if (!scored) return hits.size() >= 3 ? SurfaceObservation::ready : SurfaceObservation::pending;
    // Confirmed cells retain view statistics only. Their support owns the score.
    if (cell.confirmed) return SurfaceObservation::ready;
    cell.units = std::min(10, cell.units + 2);
    return cell.units >= 6 ? SurfaceObservation::ready : SurfaceObservation::pending;
}

// The square belongs to the original anchor. A finite hit must cross its
// interior and land beyond its exit by more than the observation error.
bool penetrates(RaySegment ray, Cell square, double size, double margin) {
    const double length = distance(ray.origin, ray.endpoint);
    if (length <= margin) return false;
    double enter = 0, leave = 1;
    const auto clip = [&](double start, double end, std::int64_t cell) {
        const double low = cell * size, high = (cell + 1) * size;
        if (end == start) return start > low && start < high;
        const double a = (low - start) / (end - start), b = (high - start) / (end - start);
        enter = std::max(enter, std::min(a, b));
        leave = std::min(leave, std::max(a, b));
        return enter < leave;
    };
    return clip(ray.origin.x, ray.endpoint.x, square.x) && clip(ray.origin.y, ray.endpoint.y, square.y)
        && (leave - enter) * length > 1e-9 && (1 - leave) * length > margin;
}

using BeamIndex = std::unordered_map<std::size_t, const GeometryBeam*>;

// The tracker deliberately drops an absent contour. Recover local positions,
// never an old track identity or its support bindings, after a genuine gap.
void resume_missing(Candidates& candidates, const CellTrackFrame& tracks, const BeamIndex& beams,
                    const GeometryProfile& profile, const FixedProjection& grid, double size) {
    if (!tracks.continuous) return;
    std::map<Cell, std::vector<CandidateCell*>, CellOrder> bins;
    for (auto& [id, candidate] : candidates) {
        if (id && !candidate.missing_frames) continue;
        for (auto& cell : candidate.cells)
            if (!cell.confirmed && cell.units) bins[grid.cell_at(cell.odom_point)].push_back(&cell);
    }
    if (bins.empty()) return;
    struct Claim {
        std::uint64_t track = 0;
        bool conflict = false;
    };
    std::map<CandidateCell*, Claim> claims;
    for (const auto& [id, indices] : tracks.beams) {
        const bool restarted = std::find(tracks.restarted.begin(), tracks.restarted.end(), id)
            != tracks.restarted.end();
        if (indices.size() < 2) continue;
        for (std::size_t i = 0; i < indices.size(); ++i) {
            const auto& beam = *beams.at(indices[i]);
            const auto p = *beam.endpoint_odom;
            const auto side = *beams.at(indices[i ? i-1 : i+1])->endpoint_odom;
            const auto tangent = unit(difference(p, side));
            if (i && i+1 < indices.size() &&
                std::abs(dot(tangent, unit(difference(p, *beams.at(indices[i+1])->endpoint_odom)))) < .9)
                continue;
            const auto bin = grid.cell_at(p);
            CandidateCell* best = nullptr;
            double nearest = size;
            bool tie = false;
            for (auto x = bin.x-1; x <= bin.x+1; ++x) {
                for (auto y = bin.y-1; y <= bin.y+1; ++y) {
                    const auto found = bins.find({x,y});
                    if (found == bins.end()) continue;
                    for (auto* cell : found->second) {
                        const auto d = distance(p, cell->odom_point);
                        const auto prior = dot(cell->tangent,cell->tangent) ? cell->tangent : tangent;
                        if (d > size || !same_surface(p, cell->odom_point, beam.origin_odom,
                                                     tangent, prior, profile)) continue;
                        if (restarted) { claims[cell].conflict = true; continue; }
                        if (best && std::abs(d - nearest) < 1e-10) tie = true;
                        else if (!best || d < nearest) { best = cell; nearest = d; tie = false; }
                    }
                }
            }
            if (!best || tie) continue;
            auto& claim = claims[best];
            claim.conflict |= claim.track && claim.track != id;
            claim.track = id;
            if (!dot(best->tangent,best->tangent)) best->tangent = tangent;
        }
    }
    // Gather first: inserting cells into the new owner may reallocate vectors.
    std::map<std::uint64_t, std::vector<CandidateCell>> incoming;
    for (auto& [id, candidate] : candidates) {
        if (id && !candidate.missing_frames) continue;
        for (auto& cell : candidate.cells) {
            const auto claim = claims.find(&cell);
            if (claim == claims.end()) continue;
            if (!claim->second.conflict) incoming[claim->second.track].push_back(std::move(cell));
            cell.units = 0;
        }
        auto& cells = candidate.cells;
        cells.erase(std::remove_if(cells.begin(), cells.end(),
            [](const CandidateCell& cell) { return !cell.units; }), cells.end());
    }
    for (auto& [id, cells] : incoming) {
        auto& dest = candidates[id].cells;
        for (auto& cell : cells) dest.push_back(std::move(cell));
    }
}

struct CandidateTraversalLimit {};

void revoke_crossed(Candidates& candidates, const GeometryScan& scan, const GeometryProfile& profile,
                    double size) {
    struct Probe {
        CandidateCell* cell;
        const Transform* anchor;
        bool crossed = false;
        bool nearby_hit = false;
        std::size_t last_ray = 0;
    };
    std::vector<Probe> probes;
    // The coarse lattice is only a lookup accelerator. Include every bin
    // touching the original square or its adjacent-cell jitter envelope.
    const double width = 16 * size, padding = 3 * size;
    const FixedProjection bins(width, {0, 0});
    std::map<Cell, std::vector<std::size_t>, CellOrder> buckets;
    for (auto& [id, candidate] : candidates) {
        for (auto& cell : candidate.cells) {
            if ((!cell.first_view && !cell.units) || cell.confirmed || cell.last_hit == scan.key.ros_stamp_ns) continue;
            const auto& p = cell.odom_point;
            const auto lo = bins.cell_at({p.x - padding, p.y - padding});
            const auto hi = bins.cell_at({p.x + padding, p.y + padding});
            for (auto x = lo.x; x <= hi.x; ++x)
                for (auto y = lo.y; y <= hi.y; ++y) buckets[{x, y}].push_back(probes.size());
            probes.push_back({&cell, cell.odom_anchor.get()});
        }
    }
    if (probes.empty()) return;
    std::vector<Cell> path;
    std::size_t ray_number = 0;
    for (const auto& beam : scan.beams) {
        ++ray_number;
        // A suspected return still shields a candidate from other rays.
        // A truncated prefix by itself is never a physical endpoint.
        if (beam.prefix && beam.prefix->obstacle) {
            const auto hit=*beam.prefix->obstacle;
            const auto bucket=buckets.find(bins.cell_at(hit));
            const auto margin=error_at(profile,distance(beam.origin_odom,hit),beam);
            if (bucket!=buckets.end()) for (auto index:bucket->second) {
                auto& probe=probes[index];
                if (distance(probe.cell->odom_point,hit)<=std::min(padding,margin))
                    probe.nearby_hit=true;
            }
        }
        const auto crossing=beam.crossing_end();
        if (!crossing) continue;
        const auto end = *crossing;
        const auto range = distance(beam.origin_odom, end);
        const auto margin = error_at(profile, range, beam);
        if (detail::evidence_cells({beam.origin_odom, end}, width, path) != FrameStatus::applied)
            throw CandidateTraversalLimit{};
        for (const auto bin : path) {
            const auto bucket = buckets.find(bin);
            if (bucket == buckets.end()) continue;
            for (const auto index : bucket->second) {
                auto& p = probes[index];
                // A square is indexed in several coarse bins. Its exact
                // intersection and endpoint protection need testing once per ray.
                if (p.last_ray == ray_number) continue;
                p.last_ray = ray_number;
                if (!beam.prefix && distance(p.cell->odom_point, end) <= std::min(padding, margin)) p.nearby_hit = true;
                if (p.crossed || p.nearby_hit) continue;
                p.crossed = penetrates({p.anchor->inverse(beam.origin_odom), p.anchor->inverse(end)},
                    p.cell->local_cell, size, margin + (p.cell->first_view ? p.cell->first_view->error : size));
            }
        }
    }
    for (const auto& p : probes) {
        if (p.crossed && !p.nearby_hit) {
            if (p.cell->units) p.cell->crossed = true;
            else p.cell->first_view.reset(); //Compatible old single-crossing retirement
        }
    }
}
struct CellSupport {
    AnchoredSupport member;
    std::string profile_id;
    std::string evidence_digest;
};
using Supports = std::map<std::string, CellSupport>;

//Compatible: stage only changed supports at the first v5 write. A refused
// frame leaves the old checkpoint and its terminal proof untouched.
void stage_unique_cells(const Supports& originals, Supports& staged) {
    for (const auto& [id, support] : originals) {
        const auto& geometry = support.member.geometry;
        Cells seen;
        for (std::size_t i = 0; i < geometry.local_cells.size(); ++i) {
            const auto cell = geometry.local_cells[i];
            if (seen.insert(cell).second) continue;
            auto& copy = staged.emplace(id, support).first->second.member.geometry;
            copy.local_cells.resize(i);
            copy.local_endpoints.resize(i);
            for (++i; i < geometry.local_cells.size(); ++i) {
                if (!seen.insert(geometry.local_cells[i]).second) continue;
                copy.local_cells.push_back(geometry.local_cells[i]);
                copy.local_endpoints.push_back(geometry.local_endpoints[i]);
            }
            break;
        }
    }
}

struct MemberScore {
    int units = 6;
    Point tangent{};  // in the original anchor frame
    template<class A> void runtime_fields(A& a) { a(units, tangent); }
};
using Scores = std::map<std::string, std::map<Cell, MemberScore, CellOrder>>;

// Copy-on-write at support granularity. An old fixed member with no
// recorded score starts at creation strength on the first new observation.
struct ScoreEdits {
    const Scores& saved;
    Scores edits{};
    auto& edit(const std::string& id) {
        auto [it, inserted] = edits.try_emplace(id);
        if (inserted) {
            const auto old = saved.find(id);
            if (old != saved.end()) it->second = old->second;
        }
        return it->second;
    }
    void publish(Scores& target, const std::set<std::string>& removed) {
        for (const auto& id : removed) {
            target.erase(id);
            edits.erase(id);
        }
        for (const auto& entry : edits) target.erase(entry.first);
        target.merge(edits);
    }
};

// Project only support members touched by this scan, once per member. Never
// include new votes or use cells being withdrawn as a reference.
class StableNeighbours {
    const FixedRaster& raster_;
    const FixedProjection& projection_;
    const StableGraphCut& graph_;
    const Supports& supports_;
    std::set<std::string> seen_;
    struct Sample {
        Point point;
        const std::string* owner;
        Cell cell;
    };
    std::map<Cell, std::vector<Sample>, CellOrder> bins_;

    void index(const std::string& id, const AnchoredSupport& member) {
        if (!seen_.insert(id).second) return;
        const Transform pose(graph_.anchors.at(member.anchor_id));
        const FixedProjection lattice(member.geometry.resolution_m, {0,0});
        for (const auto local : member.geometry.local_endpoints) {
            const auto q = pose.apply(local);
            bins_[projection_.cell_at(q)].push_back({q, &id, lattice.cell_at(local)});
        }
    }

    std::optional<Sample> nearest(Point p, double radius, bool unique = false) {
        const auto bin = projection_.cell_at(p);
        const RasterExtent area{{bin.x - 1, bin.y - 1}, {bin.x + 2, bin.y + 2}};
        const auto ids = raster_.nearby_supports(area, supports_.size());
        if (!ids || ids->empty()) return {};
        for (const auto& id : *ids) {
            const auto owner = supports_.find(id);
            if (owner != supports_.end()) index(owner->first, owner->second.member);
        }
        std::optional<Sample> match;
        bool tie = false;
        for (auto x = area.lower.x; x < area.upper.x; ++x) {
            for (auto y = area.lower.y; y < area.upper.y; ++y) {
                const auto bin = bins_.find({x, y});
                if (bin == bins_.end()) continue;
                for (const auto& sample : bin->second) {
                    const auto d = distance(sample.point, p);
                    if (d >= radius) continue;
                    if (match && match->owner != sample.owner) return {};
                    if (unique && match && std::abs(d - distance(match->point, p)) < 1e-10) {
                        tie = true;
                    } else if (!match || d < distance(match->point, p)) {
                        match = sample;
                        tie = false;
                    }
                }
            }
        }
        return tie ? std::nullopt : match;
    }

public:
    std::optional<Sample> observed(Point point, double radius) {
        return nearest(point, radius, true);
    }
    StableNeighbours(const FixedRaster& raster, const FixedProjection& projection,
                     const StableGraphCut& graph, const Supports& supports,
                     const std::set<std::string>& removed, const Supports& trimmed)
        : raster_(raster), projection_(projection), graph_(graph), supports_(supports), seen_(removed) {
        // Freeze surviving endpoints before this frame can extend the member.
        for (const auto& [id, support] : trimmed) index(id, support.member);
    }

    template<class Gap>
    std::optional<Point> same_segment(Point point, std::optional<Point> previous,
                                      std::optional<Point> next, double radius, Gap fills_gap) {
        if (supports_.empty() || (!previous && !next)) return {};
        const auto centre = nearest(point, radius);
        if (!centre) return {};
        // Require the measured segment on every available side, in order,
        // with the same tangent test as the candidate path. A neighbouring
        // pixel alone cannot absorb a post, turn or a new end of the wall.
        bool supported = false;
        for (const auto& side : {previous, next}) {
            if (!side) continue;
            const auto neighbour = nearest(*side, radius);
            // A proven wall can have a single retired member between two
            // surviving segments. Require the other side on the old support.
            if (!neighbour && fills_gap(*side)) continue;
            if (!neighbour || neighbour->owner != centre->owner ||
                dot(unit(difference(*side, point)), unit(difference(neighbour->point, centre->point))) < .9)
                return {};
            supported = true;
        }
        if (!supported) return {};
        return centre->point;
    }
};

struct CrossingContext {
    double size;
    const FixedProjection& projection;
    const Transform& anchor;
    const Transform& odom;
    const StableGraphCut& graph;
    const GeometryScan& scan;
    const GeometryProfile* profile;
};
//Compatible Original measured-free qualification and retirement for v0/v1.
void stage_crossings(const CrossingContext& context, const std::vector<Cell>& measured,
                     const FixedRaster& raster, const Supports& originals, Supports& supports,
                     std::set<std::string>& removed) {
    const auto profile = context.profile;
    const auto& graph = context.graph;
    const auto& anchor = context.anchor;
    const auto& scan = context.scan;
    const auto world = [&](Point p) { return anchor.apply(context.odom.inverse(p)); };
    // Only multi-frame measured free evidence can retire a stable member.
    // Inferred clears never do. Require an actual through-ray on this scan
    // as well, and let every current hit protect its entire error region.
    std::set<std::string> crossed_supports;
    Cells measured_world;
    if (!originals.empty()) {
        for (const auto cell : measured) {
            const auto w = context.projection.cell_at(
                anchor.apply({(cell.x + .5) * context.size, (cell.y + .5) * context.size}));
            measured_world.insert(w);
            const auto ids = raster.nearby_supports({w, {w.x + 1, w.y + 1}}, originals.size());
            if (ids) crossed_supports.insert(ids->begin(), ids->end());
        }
    }
    if (profile) {
        for (const auto& id : crossed_supports) {
            const auto old = originals.find(id);
            if (old == originals.end()) continue;
            const Transform installed(graph.anchors.at(old->second.member.anchor_id));
            auto replacement = old->second;
            auto& geometry = replacement.member.geometry;
            geometry.local_cells.clear();
            geometry.local_endpoints.clear();
            const auto& original = old->second.member.geometry;
            for (std::size_t i = 0; i < original.local_cells.size(); ++i) {
                const auto cell = original.local_cells[i];
                const auto point = installed.apply(original.local_endpoints[i]);
                bool crossed = false, protected_hit = false;
                if (measured_world.count(context.projection.cell_at(point))) {
                    for (const auto& beam : scan.beams) {
                        if (beam.kind != BeamKind::hit || !beam.endpoint_odom) continue;
                        const auto endpoint = world(*beam.endpoint_odom);
                        const auto margin = error_at(*profile, distance(beam.origin_odom, *beam.endpoint_odom), beam);
                        protected_hit |= distance(point, endpoint) <= margin + context.size;
                        crossed |= penetrates({installed.inverse(world(beam.origin_odom)), installed.inverse(endpoint)},
                                               cell, context.size, margin + context.size);
                    }
                }
                if (!crossed || protected_hit) {
                    geometry.local_cells.push_back(cell);
                    geometry.local_endpoints.push_back(original.local_endpoints[i]);
                }
            }
            if (geometry.local_cells.size() != original.local_cells.size()) {
                if (geometry.local_cells.empty()) {
                    removed.insert(id);
                } else {
                    supports.emplace(id, std::move(replacement));
                }
            }
        }
    }
}


// A broad-phase page can contain multiple walls. Only a finite ray crossing
// the original member square can debit that member, once per scan.
void score_crossings(const CrossingContext& ctx, const FreeFrame& frame, const FreeUpdate& current,
                     const FixedRaster& raster, const Supports& originals, Supports& staged,
                     std::set<std::string>& removed, ScoreEdits& scores, Candidate& residual) {
    if (!ctx.profile || originals.empty() || current.hit_pages.empty()) return;
    struct Ray { Point origin, end; double margin; };
    std::vector<Ray> rays;
    std::vector<std::pair<Point,double>> obstacles;
    const auto world = [&](Point p) { return ctx.anchor.apply(ctx.odom.inverse(p)); };
    for (const auto& beam : ctx.scan.beams) {
        const auto hit=beam.prefix ? beam.prefix->obstacle : beam.measured_end();
        if (hit) obstacles.emplace_back(world(*hit),
            error_at(*ctx.profile,distance(beam.origin_odom,*hit),beam)+ctx.size);
        if (!beam.measured_end()) continue;
        const auto end=beam.crossing_end().value_or(beam.origin_odom);
        const auto range = distance(beam.origin_odom, end);
        rays.push_back({world(beam.origin_odom), world(end),
                        error_at(*ctx.profile, range, beam) + ctx.size});
    }
    std::map<Cell, std::vector<std::size_t>, CellOrder> pages;
    for (const auto& item : current.hit_pages) pages[item.page].push_back(item.ray);
    std::set<std::string> ids;
    for (const auto& page : pages) {
        const auto centre = ctx.anchor.apply({(page.first.x + .5) * free_tile_side * ctx.size,
                                              (page.first.y + .5) * free_tile_side * ctx.size});
        const auto c = ctx.projection.cell_at(centre);
        // The half diagonal of a rotated page plus a member fits in one page width.
        const auto found = raster.nearby_supports({{c.x-free_tile_side,c.y-free_tile_side},
            {c.x+free_tile_side+1,c.y+free_tile_side+1}}, originals.size());
        if (found) ids.insert(found->begin(), found->end());
    }
    const FixedProjection local(ctx.size, {0,0});
    for (const auto& id : ids) {
        if (removed.count(id)) continue;
        const auto migrated = staged.find(id);
        const auto& support = migrated == staged.end() ? originals.at(id) : migrated->second;
        const auto& member = support.member;
        const auto& g = member.geometry;
        const Transform installed(ctx.graph.anchors.at(member.anchor_id));
        std::vector<std::size_t> retire;
        for (std::size_t i = 0; i < g.local_cells.size(); ++i) {
            const auto cell = g.local_cells[i];
            const auto p = installed.apply(g.local_endpoints[i]);
            const auto in_frame = ctx.anchor.inverse(p);
            if (std::binary_search(frame.protected_cells.begin(), frame.protected_cells.end(),
                                   local.cell_at(in_frame), CellOrder{})) continue;
            // Rotation may put the measured path in a different page from
            // the endpoint. Include the whole member, not just its centre.
            const auto lo = local.cell_at({in_frame.x - 2*ctx.size, in_frame.y - 2*ctx.size});
            const auto hi = local.cell_at({in_frame.x + 2*ctx.size, in_frame.y + 2*ctx.size});
            bool crossed = false;
            for (auto x = tile_axis(lo.x); !crossed && x <= tile_axis(hi.x); ++x) {
                for (auto y = tile_axis(lo.y); !crossed && y <= tile_axis(hi.y); ++y) {
                    const auto page = pages.find({x,y});
                    if (page == pages.end()) continue;
                    for (auto j : page->second) {
                        const auto& ray = rays[j];
                        if (penetrates({installed.inverse(ray.origin), installed.inverse(ray.end)}, cell,
                                       ctx.size, ray.margin)) {
                            crossed = true;
                            break;
                        }
                    }
                }
            }
            if (!crossed || std::any_of(obstacles.begin(), obstacles.end(), [&](const auto& hit) {
                return distance(p, hit.first) <= hit.second;
            })) continue;
            auto& members = scores.edit(id);
            auto& score = members[cell];
            score.units -= 2;
            if (score.units > 2) continue;
            // Keep the exact remainder and original geometry without binding
            // the next track to a retired support or casting a new hit.
            const auto origin = ctx.odom.apply(ctx.anchor.inverse(installed.apply({0,0})));
            const Transform pose({origin, installed.p.yaw - ctx.anchor.p.yaw + ctx.odom.p.yaw});
            const auto odom_point = pose.apply(g.local_endpoints[i]);
            CandidateCell old{member.anchor_id, cell, g.local_endpoints[i], odom_point,
                              ctx.projection.cell_at(p), std::make_shared<Transform>(pose), {}, {}};
            old.tangent = difference(pose.apply(score.tangent), origin);
            old.units = score.units;
            residual.cells.push_back(std::move(old));
            members.erase(cell);
            retire.push_back(i);
        }
        if (retire.empty()) continue;
        if (retire.size() == g.local_cells.size()) {
            removed.insert(id);
            continue;
        }
        SupportGeometry replacement{g.resolution_m, {}, {}};
        for (std::size_t i = 0; i < g.local_cells.size(); ++i) {
            if (std::binary_search(retire.begin(), retire.end(), i)) continue;
            replacement.local_cells.push_back(g.local_cells[i]);
            replacement.local_endpoints.push_back(g.local_endpoints[i]);
        }
        staged.try_emplace(id, support).first->second.member.geometry = std::move(replacement);
    }
}

std::uint64_t checksum(const std::vector<std::uint8_t>& pixels) {
    std::uint64_t value = 14695981039346656037ull;
    for (auto byte : pixels) value = (value ^ byte) * 1099511628211ull;
    return value;
}
bool digest_valid(const std::string& value) {
    return value.size() == 64 && value.find_first_not_of("0123456789abcdef") == std::string::npos;
}
}  // namespace

template<class A> void runtime_fields(A& a, FixedGrid& grid) {
    a(grid.extent.lower,grid.extent.upper,grid.origin,grid.version,grid.pixels);
}

struct CellRuntimeCut::Data {
    bool scored = false;
    std::uint64_t last_sequence = 0;
    Scores scores;
    FreeEvidence free{.03, FreeEvidence::Mode::cells};
    GeometryTracker tracker;
    Candidates candidates;
    Cells candidate_world;
    std::optional<std::uint64_t> last_stamp;
    std::uint64_t persistent_revision = 0, evidence_revision = 0, identity = 0, structural_checksum = 0;
    std::uint64_t independent_frame = 0, last_sample = 0, last_received = 0;
    std::optional<ScanSource> independent_source;
    bool display_dirty = true;
    std::shared_ptr<const FixedGrid> display;
    std::optional<RasterExtent> minimum_extent;
};

using DepthMap = std::map<Cell,std::uint8_t,CellOrder>;
struct CellEvidence::State {
    // Coordinates are valid for this immutable anchor table and lattice.
    // Adding an anchor preserves old poses. Moving one invalidates the layer.
    std::optional<DepthMap> depth;
    mutable bool depth_dirty=false;
    bool scored = false;
    std::uint64_t last_sequence = 0;
    Scores scores;
    State(Point origin, RasterExtent extent, double size)
        : size(size), lattice_origin(origin), projection(size, origin),
          raster(size, origin, extent, FixedRaster::Mode::cells), free(size, FreeEvidence::Mode::cells) {}
    double size;
    Point lattice_origin;
    FixedProjection projection;
    FixedRaster raster;
    FreeEvidence free;
    GeometryTracker tracker;
    std::optional<StableGraphCut> graph;
    Candidates candidates;
    Cells candidate_world;
    Supports supports;
    //Compatible: pre-v5 records must keep their original geometry through replay.
    bool repeated_cells = false;
    std::optional<std::uint64_t> last_stamp;
    std::uint64_t persistent_revision = 0;
    std::uint64_t evidence_revision = 0;
    std::uint64_t identity = 0;
    std::uint64_t independent_frame = 0, last_sample = 0, last_received = 0;
    std::optional<ScanSource> independent_source;
    mutable bool display_dirty = true;
    mutable std::shared_ptr<const FixedGrid> display;
};

CellEvidence::CellEvidence(Point origin, RasterExtent extent, double resolution_m)
    : state_(std::make_unique<State>(origin, extent, resolution_m)) {}
CellEvidence::~CellEvidence() = default;

void CellEvidence::interrupt_confirmation() {
    // Drop transient votes without rewinding source clocks or durable evidence.
    // Preserve stable supports, free masks, graph and all revision high waters.
    auto& s = *state_;
    s.free = FreeEvidence(s.size, FreeEvidence::Mode::cells);
    s.tracker.reset();
    s.candidates.clear();
    s.candidate_world.clear();
    s.display_dirty = true;
}

void CellEvidence::begin_epoch() {
    interrupt_confirmation();
    auto& s = *state_;
    s.last_stamp.reset();
    s.independent_source.reset();
    s.last_sequence = 0;
    s.independent_frame = s.last_sample = s.last_received = 0;
}

bool CellEvidence::apply_graph(std::uint64_t expected, const StableGraphCut& graph) {
    auto& s = *state_;
    if (expected != revision() || (s.graph && graph.sequence <= s.graph->sequence)) return false;
    bool reset = s.graph && s.graph->reference_generation != graph.reference_generation;
    if (s.graph) {
        for (const auto& [id, pose] : s.graph->anchors) {
            const auto next = graph.anchors.find(id);
            if (next == graph.anchors.end()) throw std::invalid_argument("graph cut omits an installed anchor");
            reset |= !same_pose(pose, next->second);
        }
    }
    auto staged = graph;
    if (s.evidence_revision == std::numeric_limits<std::uint64_t>::max()) throw std::overflow_error("evidence exhausted");
    FreeEvidence empty(s.size, FreeEvidence::Mode::cells);
    RasterBatch batch;
    batch.expected_revision = s.raster.current().revision;
    //Compatible Graph-only cuts preserve the last committed projection, including
    // the empty v3 baseline before the first successful journal write.
    batch.sampling = s.raster.current().sampling;
    batch.anchor_poses = graph.anchors;
    batch.minimum_extent = graph.minimum_extent;
    if (!s.raster.commit(batch)) return false;
    if (reset && s.depth && !s.depth->empty()) {
        s.depth->clear();
        s.depth_dirty=s.display_dirty=true;
        s.persistent_revision=++s.evidence_revision;
    } else if (s.raster.current().content_changed) s.persistent_revision = ++s.evidence_revision;
    s.display_dirty |= s.raster.current().content_changed || (reset && !s.candidate_world.empty());
    s.graph.emplace(std::move(staged));
    if (reset) {
        s.tracker.reset();
        s.free = std::move(empty);
        s.candidates.clear();
        s.candidate_world.clear();
    }
    return true;
}

StableFrameResult CellEvidence::consume(std::uint64_t expected, const StableBasis& basis,
                                      const GeometryScan& scan, const GeometryProfile* profile,
                                      std::uint64_t now, bool historical_deadline, CellFrameTiming* timing) {
    using Clock = std::chrono::steady_clock;
    const auto started = timing ? Clock::now() : Clock::time_point{};
    auto stage = started;
    if (timing) *timing = {};
    const auto mark = [&](double CellFrameTiming::*field) {
        if (!timing) return;
        const auto end = Clock::now();
        timing->*field = std::chrono::duration<double, std::milli>(end - stage).count();
        stage = end;
    };
    static_assert(std::is_nothrow_move_assignable_v<FreeEvidence>);
    auto& s = *state_;
    if (expected != revision() || !s.graph || basis.graph_sequence != s.graph->sequence
        || !s.graph->anchors.count(basis.anchor_id))
        return {StableFrameStatus::stale_cut, GeometryStatus::non_independent, false};
    if (s.last_stamp && scan.key.ros_stamp_ns <= *s.last_stamp)
        return {StableFrameStatus::duplicate, GeometryStatus::non_independent, false};
    const auto& source = scan.key.source;
    const bool scored = scores_surfaces(scan.map_write_version) && scan.association == GeometryAssociation::direct_overlap;
    const bool same_source = s.independent_source && s.independent_source->backend_boot == source.backend_boot
        && s.independent_source->bridge_boot_id == source.bridge_boot_id
        && s.independent_source->capture_generation == source.capture_generation
        && s.independent_source->clock_generation == source.clock_generation;
    if (same_source && s.independent_frame
        && (scan.sample_steady_ns <= s.last_sample || scan.received_steady_ns <= s.last_received
            || (scored && s.scored && scan.key.sequence && scan.key.sequence <= s.last_sequence)))
        return {StableFrameStatus::duplicate, GeometryStatus::non_independent, false};
    if (s.evidence_revision == std::numeric_limits<std::uint64_t>::max()) throw std::overflow_error("evidence exhausted");

    auto next_source = scan.key.source;
    auto tracker = s.tracker;
    auto free = s.free;
    //Compatible The old window does not encode misses or partial debits.
    auto candidates = scored && !s.scored ? Candidates{} : s.candidates;
    ScoreEdits scores{s.scores};
    Candidate residual;
    mark(&CellFrameTiming::copy_ms);
    // Stage only edited support records. Unrelated archived geometry is not
    // copied on every scan; node transfer publishes edits after raster commit.
    Supports supports;
    const bool unique_cells = scan.map_write_version >= 5;
    bool repeated_cells = s.repeated_cells;
    if (unique_cells && repeated_cells) {
        stage_unique_cells(s.supports, supports);
        repeated_cells = false;
    }
    auto identity = s.identity;
    CellTrackFrame tracks;
    const auto geometry = tracker.update(scan, profile, now, historical_deadline, &tracks);
    if (geometry.status == GeometryStatus::non_independent)
        return {StableFrameStatus::duplicate, geometry.status, false};
    mark(&CellFrameTiming::tracking_ms);
    const auto& graph = *s.graph;
    const Transform anchor(graph.anchors.at(basis.anchor_id)), odom(basis.odom_basis);
    const auto world = [&](Point p) { return anchor.apply(odom.inverse(p)); };
    const FixedProjection local(s.size, {0, 0});
    RasterBatch batch;
    batch.expected_revision = s.raster.current().revision;
    //Compatible Replaying a pre-v4 tail must reproduce every old checkpoint digest.
    batch.sampling = scan.map_write_version >= 4 ? FreeSampling::center : s.raster.current().sampling;
    FreeFrame frame{scan.key.ros_stamp_ns, scan.sample_steady_ns,
        {scan.key.source, graph.reference_generation, graph.anchor_digest, basis.anchor_id}, {}};
    //Compatible Replay the original free window for unmarked, v1 and v2 scans.
    frame.protection_as_hits = scan.map_write_version < 3;
    std::vector<Cell> local_revocations;
    bool unresolved = false;
    DepthMap changes;
    std::map<Cell,std::int64_t,CellOrder> captures;
    bool depth_changed=scan.depth && !s.depth;
    try {
        std::optional<RasterExtent> extent;
        const auto include = [&](Point p) {
            const auto cell = s.projection.cell_at(p);
            if (!extent) extent = RasterExtent{cell, {cell.x + 1, cell.y + 1}};
            extent->lower = {std::min(extent->lower.x, cell.x), std::min(extent->lower.y, cell.y)};
            extent->upper = {std::max(extent->upper.x, cell.x + 1), std::max(extent->upper.y, cell.y + 1)};
        };
        std::vector<Cell> path;
        for (const auto& beam : scan.beams) {
            if (beam.prefix) {
                frame.bounded=true;
                if (auto end=beam.measured_end()) {
                    include(world(beam.origin_odom));
                    include(world(*end));
                    frame.hits.push_back({odom.inverse(beam.origin_odom),odom.inverse(*end)});
                }
                if (beam.prefix->obstacle && beam.kind!=BeamKind::hit) {
                    const auto cell=local.cell_at(odom.inverse(*beam.prefix->obstacle));
                    frame.protected_cells.push_back(cell);
                    frame.protected_obstacles.push_back(cell);
                }
            }
            if (!beam.endpoint_odom || (beam.kind != BeamKind::hit && beam.kind != BeamKind::clear)) continue;
            if (beam.position_error_m && (!std::isfinite(*beam.position_error_m) || *beam.position_error_m < 0))
                throw std::invalid_argument("invalid beam uncertainty");
            const auto origin = world(beam.origin_odom), endpoint = world(*beam.endpoint_odom);
            include(origin);
            include(endpoint);
            const RaySegment ray{odom.inverse(beam.origin_odom), odom.inverse(*beam.endpoint_odom)};
            if (beam.kind == BeamKind::clear) frame.clears.push_back(ray);
            else {
                if (beam.prefix) frame.physical_hits.push_back(local.cell_at(ray.endpoint));
                else frame.hits.push_back(ray); //Compatible old hits grant the complete segment
                batch.transient_hits.push_back(s.projection.cell_at(endpoint));
                if (profile) {
                    const auto range = distance(ray.origin, ray.endpoint);
                    const auto direction = unit(difference(ray.endpoint, ray.origin));
                    const auto [radial, lateral] = beam.position_error_m
                        ? RayErrors{profile->range_sigma_m + *beam.position_error_m, *beam.position_error_m}
                        : ray_errors(*profile, range);
                    const auto radius = std::max(radial, lateral) + s.size;
                    const auto lo = local.cell_at({ray.endpoint.x - radius, ray.endpoint.y - radius});
                    const auto hi = local.cell_at({ray.endpoint.x + radius, ray.endpoint.y + radius});
                    if (hi.x - lo.x > 256 || hi.y - lo.y > 256)
                        return {StableFrameStatus::capacity, geometry.status, false, "hit_footprint"};
                    for (auto x = lo.x; x <= hi.x; ++x) {
                        for (auto y = lo.y; y <= hi.y; ++y) {
                            const Point centre{(x + .5) * s.size, (y + .5) * s.size};
                            const auto d = difference(centre, ray.endpoint);
                            if (std::abs(dot(d, direction)) > radial + s.size * .707107
                               || std::abs(d.x * direction.y - d.y * direction.x) > lateral + s.size * .707107)
                                continue;
                            frame.protected_cells.push_back({x, y});
                        }
                    }
                }
                const double length = distance(origin, endpoint);
                if (!beam.prefix && length > 0 && length <= 5) {
                    const Point end{origin.x + 5 * (endpoint.x - origin.x) / length,
                                    origin.y + 5 * (endpoint.y - origin.y) / length};
                    const RaySegment tail{{endpoint.x - s.lattice_origin.x, endpoint.y - s.lattice_origin.y},
                                          {end.x - s.lattice_origin.x, end.y - s.lattice_origin.y}};
                    if (detail::evidence_cells(tail, s.size, path) != FrameStatus::applied)
                        return {StableFrameStatus::capacity, geometry.status, false, "world_tail"};
                    batch.inferred_invalidations.insert(batch.inferred_invalidations.end(), path.begin(), path.end());
                    if (detail::evidence_cells({ray.endpoint, anchor.inverse(end)}, s.size, path) != FrameStatus::applied)
                        return {StableFrameStatus::capacity, geometry.status, false, "local_tail"};
                    local_revocations.insert(local_revocations.end(), path.begin(), path.end());
                }
            }
        }
        // Aggregate in anchor lattice before projection. Exact measured world
        // endpoints above remain in the union; this only removes duplicates.
        if (timing) {
            timing->protected_cells = frame.protected_cells.size();
            timing->transient_cells = batch.transient_hits.size() + frame.protected_cells.size();
        }
        const auto deduplicate = [](std::vector<Cell>& cells) {
            std::sort(cells.begin(), cells.end(), CellOrder{});
            cells.erase(std::unique(cells.begin(), cells.end()), cells.end());
        };
        deduplicate(frame.protected_cells);
        for (const auto cell : frame.protected_cells) {
            const Point centre{(cell.x + .5) * s.size, (cell.y + .5) * s.size};
            const auto target = s.projection.cell_at(anchor.apply(centre));
            batch.transient_hits.push_back(target);
            if (!frame.protection_as_hits && s.raster.cell_evidence(target).stable)
                frame.protected_obstacles.push_back(cell);
        }
        deduplicate(batch.transient_hits);
        if (timing) {
            timing->protected_unique = frame.protected_cells.size();
            timing->transient_unique = batch.transient_hits.size();
        }
        if (scan.depth) for (const auto& sample : *scan.depth) {
            const auto point=world(sample.odom);
            const auto cell=s.projection.cell_at(point);
            if (sample.state>3) throw std::invalid_argument("unknown stable terrain state");
            if (!sample.state) continue; // Unknown never revokes a confirmed class.
            include(point);
            auto& state=changes[cell];
            // Decode preserves capture order. Only simultaneous samples
            // compete by severity when reprojection collapses cells.
            auto& stamp=captures[cell];
            if (sample.stamp>stamp) state=sample.state;
            else if (sample.stamp==stamp) state=std::max(state,sample.state);
            stamp=std::max(stamp,sample.stamp);
        }
        batch.minimum_extent = extent;
        free.revoke_inferred(local_revocations);
        mark(&CellFrameTiming::rays_ms);
        FreeFrameTiming free_timing;
        const auto qualified = free.update(frame, [&](const AnchorScope&, Cell cell) {
            const Point p = anchor.apply({(cell.x + .5) * s.size, (cell.y + .5) * s.size});
            return s.raster.cell_evidence(s.projection.cell_at(p)).stable ? 5.0 : 0.0;
        }, timing ? &free_timing : nullptr);
        if (timing) {
            timing->free_trace_ms = free_timing.trace_ms;
            timing->free_aggregate_ms = free_timing.aggregate_ms;
            timing->free_prior_ms = free_timing.prior_ms;
            timing->free_stage_ms = free_timing.stage_ms;
            timing->free_write_ms = free_timing.write_ms;
        }
        if (qualified.status == FrameStatus::repeated_or_older)
            return {StableFrameStatus::duplicate, geometry.status, false};
        if (qualified.status != FrameStatus::applied)
            return {StableFrameStatus::capacity, geometry.status, false,
                    qualified.status == FrameStatus::ray_capacity ? "ray_span" : "invalid_ray"};
        free.revoke_inferred(local_revocations);
        const auto add_tiles = [&](const std::vector<Cell>& cells, FreeLayer layer) {
            for (const auto& [index, mask] : masks_of(cells)) {
                auto replacement = s.raster.free_mask(basis.anchor_id, index, layer).value_or(FreeMask{});
                for (std::size_t i = 0; i < mask.size(); ++i) replacement[i] |= mask[i];
                batch.free_tiles.push_back({basis.anchor_id, index, replacement, layer});
            }
        };
        add_tiles(qualified.measured, FreeLayer::measured);
        add_tiles(qualified.inferred_cells, FreeLayer::inferred);
        mark(&CellFrameTiming::free_ms);

        std::set<std::string> removed(geometry.moved_support_ids.begin(), geometry.moved_support_ids.end());
        const CrossingContext context{s.size, s.projection, anchor, odom, graph, scan, profile};
        if (scored) {
            score_crossings(context, frame, qualified, s.raster, s.supports, supports, removed, scores, residual);
            for (const auto& id : removed) tracker.forget_support(id);
        } else {
            stage_crossings(context, qualified.measured, s.raster, s.supports, supports, removed);
        }
        mark(&CellFrameTiming::crossing_ms);
        for (const auto& id : removed) supports.erase(id);
        for (auto& [track, candidate] : candidates) {
            (void)track;
            for (auto& cell : candidate.cells) {
                if (!cell.confirmed) continue;
                const auto owner = candidate.support_ids.find(cell.anchor);
                if (owner == candidate.support_ids.end()) continue;
                bool retired = removed.count(owner->second);
                const auto replacement = supports.find(owner->second);
                if (replacement != supports.end()) {
                    const auto& cells = replacement->second.member.geometry.local_cells;
                    retired |= std::find(cells.begin(), cells.end(), cell.local_cell) == cells.end();
                }
                if (retired) {
                    cell.units = 0;
                    cell.confirmed = false;
                    cell.hits.clear();
                    cell.first_view.reset();
                }
            }
            for (auto it = candidate.support_ids.begin(); it != candidate.support_ids.end();) {
                if (removed.count(it->second)) it = candidate.support_ids.erase(it);
                else ++it;
            }
            if (scored) {
                auto& cells = candidate.cells;
                cells.erase(std::remove_if(cells.begin(), cells.end(), [](const CandidateCell& c) {
                    return !c.confirmed && !c.units;
                }), cells.end());
            }
        }
        // Track identity never transfers. Only a uniquely matched missing
        // position can carry its remaining confidence into a new track.
        const bool independent = geometry.status != GeometryStatus::non_independent;
        for (auto it = candidates.begin(); independent && it != candidates.end();) {
            auto& c = it->second;
            if (tracks.beams.count(it->first)) {
                ++it;
            } else if (scored && tracks.continuous && (!it->first || c.missing_frames ||
                       std::binary_search(tracks.unmatched.begin(), tracks.unmatched.end(), it->first))) {
                c.missing_frames = 1;
                c.cells.erase(std::remove_if(c.cells.begin(), c.cells.end(),
                    [](const CandidateCell& cell) { return cell.confirmed; }), c.cells.end());
                c.support_ids.clear();
                ++it;
            } else if (!scored && tracks.continuous && (c.missing_frames ||
                       std::binary_search(tracks.unmatched.begin(), tracks.unmatched.end(), it->first))
                       && ++c.missing_frames <= GeometryLimits{}.max_frames) {
                ++it;
            } else {
                it = candidates.erase(it);
            }
        }
        Cells candidate_world;
        const bool adaptive = scan.association == GeometryAssociation::direct_overlap;
        std::optional<StableNeighbours> neighbours;
        if (adaptive) neighbours.emplace(s.raster, s.projection, graph, s.supports, removed, supports);
        std::map<std::string, Cells> credited;
        const auto credit = [&](Point point, Cell target, Point tangent) {
            if (!scored || !profile) return false;
            const auto sample = neighbours->observed(world(point), s.size);
            if (!sample || (dot(tangent,tangent) && !(s.projection.cell_at(sample->point) == target)))
                return false;
            const auto& id = *sample->owner;
            auto& score = scores.edit(id)[sample->cell];
            if (dot(tangent, tangent) > 0) {
                const auto& owner = s.supports.at(id).member.anchor_id;
                const auto angle = anchor.p.yaw - odom.p.yaw - graph.anchors.at(owner).yaw;
                const Point t = Transform({{0,0}, angle}).apply(tangent);
                if (dot(score.tangent, score.tangent) && std::abs(dot(t, score.tangent)) < .9)
                    return false;
                if (!dot(score.tangent, score.tangent)) score.tangent = t;
            }
            if (credited[id].insert(sample->cell).second) score.units = std::min(10, score.units + 2);
            return true;
        };
        BeamIndex hits_by_index;
        for (const auto& beam : scan.beams) {
            if (beam.kind == BeamKind::hit && beam.endpoint_odom) hits_by_index.emplace(beam.index, &beam);
        }
        if (scored && profile) resume_missing(candidates, tracks, hits_by_index, *profile, local, s.size);
        std::map<std::uint64_t, const GeometryContour*> qualified_contours;
        for (const auto& contour : geometry.stable)
            qualified_contours.emplace(contour.local_track_id, &contour);
        const auto reserved_ids = tracker.bound_support_ids();
        std::set<std::string> reserved(reserved_ids.begin(), reserved_ids.end());
        std::shared_ptr<const Transform> frame_anchor;
        for (const auto& [id, indices] : tracks.beams) {
            auto& candidate = candidates[id];
            const auto previous_cells = candidate.cells.size();
            std::map<Cell, std::size_t, CellOrder> by_odom_cell;
            Cells anchor_cells;
            for (std::size_t j = 0; j < previous_cells; ++j) {
                by_odom_cell.emplace(local.cell_at(candidate.cells[j].odom_point), j);
                if (candidate.cells[j].anchor == basis.anchor_id)
                    anchor_cells.insert(candidate.cells[j].local_cell);
            }
            std::set<std::string> changed_supports;
            std::set<std::string> bound;
            const auto qualified_track = qualified_contours.find(id);
            const GeometryContour* contour = qualified_track == qualified_contours.end() ? nullptr : qualified_track->second;
            std::unordered_set<std::size_t> qualified_indices;
            if (contour) {
                bound.insert(contour->support_ids.begin(), contour->support_ids.end());
                if (scored) for (const auto& old : removed) bound.erase(old);
                qualified_indices.insert(contour->beam_indices.begin(), contour->beam_indices.end());
            }
            const auto unmatched = std::numeric_limits<std::size_t>::max();
            struct Sample {
                std::size_t cell;
                bool established = false;
                bool first_ready = false;
                bool second_ready = false;
                bool qualified = false;
            };
            std::vector<Sample> samples(indices.size(), {unmatched});
            for (std::size_t pos = 0; pos < indices.size(); ++pos) {
                const auto index = indices[pos];
                const auto& beam = *hits_by_index.at(index);
                const auto point = *beam.endpoint_odom;
                Point tangent{};
                if (pos) tangent = unit(difference(point, *hits_by_index.at(indices[pos - 1])->endpoint_odom));
                if (pos + 1 < indices.size()) {
                    const auto next = unit(difference(*hits_by_index.at(indices[pos + 1])->endpoint_odom, point));
                    if (pos && std::abs(dot(tangent, next)) < .9) {
                        unresolved = true;
                        if (adaptive) candidate_world.insert(s.projection.cell_at(world(point)));
                        continue;
                    }
                    tangent = next;
                }
                if (dot(tangent, tangent) < .5) {
                    if (scored) credit(point, s.projection.cell_at(world(point)), {});
                    if (adaptive) candidate_world.insert(s.projection.cell_at(world(point)));
                    continue;
                }
                const bool qualified_hit = qualified_indices.count(index) != 0;
                // Reacquisition after a window reset cannot create another
                // persistent contributor for an already-confirmed world cell.
                auto target_world = s.projection.cell_at(world(point));
                bool stable = s.raster.cell_evidence(target_world).stable;
                if (neighbours && !stable) {
                    const auto at = [&](std::size_t beam_index) {
                        return world(*hits_by_index.at(beam_index)->endpoint_odom);
                    };
                    const auto radius = std::min({s.size, profile->stable_residual_m,
                        2 * error_at(*profile, distance(beam.origin_odom, point), beam)});
                    const auto reference = neighbours->same_segment(world(point),
                        pos ? std::optional<Point>(at(indices[pos - 1])) : std::nullopt,
                        pos + 1 < indices.size() ? std::optional<Point>(at(indices[pos + 1])) : std::nullopt,
                        radius, [&](Point side) {
                            if (!scored) return false;
                            const auto q = odom.apply(anchor.inverse(side));
                            const auto bin = local.cell_at(q);
                            for (auto x = bin.x-1; x <= bin.x+1; ++x)
                                for (auto y = bin.y-1; y <= bin.y+1; ++y) {
                                    const auto found = by_odom_cell.find({x,y});
                                    if (found == by_odom_cell.end() || found->second >= previous_cells) continue;
                                    const auto& c = candidate.cells[found->second];
                                    if (!c.confirmed && c.units && distance(q,c.odom_point) < radius &&
                                        same_surface(q,c.odom_point,beam.origin_odom,tangent,c.tangent,*profile))
                                        return true;
                                }
                            return false;
                        });
                    if (reference) {
                        target_world = s.projection.cell_at(*reference);
                        stable = true;
                        // A reset may have dropped the observation window.
                        // Rebuild statistics at the original endpoint, without
                        // creating a support, borrowing votes or binding a track.
                        const auto p = anchor.inverse(*reference);
                        const auto centre = odom.apply(p);
                        if (by_odom_cell.emplace(local.cell_at(centre), candidate.cells.size()).second) {
                            if (!frame_anchor) frame_anchor = std::make_shared<const Transform>(odom);
                            const View view{beam.origin_odom, centre,
                                error_at(*profile, distance(beam.origin_odom, point), beam)};
                            candidate.cells.push_back({basis.anchor_id, local.cell_at(p), p, centre,
                                target_world, frame_anchor, view, {}, true});
                            candidate.cells.back().tangent = tangent;
                        }
                    }
                }
                if (stable) {
                    samples[pos].established = credit(point, target_world, tangent);
                    const auto stable_bin = local.cell_at(point);
                    for (auto x = stable_bin.x - 1; x <= stable_bin.x + 1; ++x) {
                        for (auto y = stable_bin.y - 1; y <= stable_bin.y + 1; ++y) {
                            const auto found = by_odom_cell.find({x, y});
                            if (found == by_odom_cell.end()) continue;
                            auto& existing = candidate.cells[found->second];
                            if (!existing.confirmed || existing.last_hit == scan.key.ros_stamp_ns
                                || (adaptive && !(existing.display_cell == target_world))
                                || !same_surface(point, existing.odom_point, beam.origin_odom, tangent, existing.tangent, *profile)
                                || distance(point, existing.odom_point) > s.size) continue;
                            existing.last_hit = scan.key.ros_stamp_ns;
                            observe_surface(existing, point, beam.origin_odom, tangent, *profile,
                                            s.independent_frame + 1, scored);
                            const View view{beam.origin_odom, existing.odom_point,
                                            error_at(*profile, distance(beam.origin_odom, point), beam)};
                            if (existing.first_view && distinct_views(*existing.first_view, view)) {
                                existing.run.count = std::min<std::size_t>(3, existing.run.count + 1);
                                existing.run.sample = view;
                                existing.run.first_stamp = scan.key.ros_stamp_ns;
                            }
                        }
                    }
                    if (!qualified_hit) continue;
                    const auto owners = s.raster.nearby_supports(
                        {target_world, {target_world.x + 1, target_world.y + 1}});
                    if (owners && owners->size() == 1) {
                        const auto& id = owners->front();
                        if (!removed.count(id) && s.supports.count(id) && (bound.count(id)
                            || !reserved.count(id))) bound.insert(id);
                    }
                    continue;
                }
                const auto bin = local.cell_at(point);
                std::size_t best = candidate.cells.size();
                double nearest = std::numeric_limits<double>::infinity();
                bool ambiguous = false;
                const double error = error_at(*profile, distance(beam.origin_odom, point), beam);
                for (auto x = bin.x - 1; x <= bin.x + 1; ++x) {
                    for (auto y = bin.y - 1; y <= bin.y + 1; ++y) {
                        const auto found = by_odom_cell.find({x, y});
                        if (found == by_odom_cell.end() || found->second >= previous_cells) continue;
                        const auto j = found->second;
                        if (adaptive && candidate.cells[j].confirmed) continue;
                        if (!same_surface(point, candidate.cells[j].odom_point, beam.origin_odom, tangent,
                                          candidate.cells[j].tangent, *profile)) continue;
                        const double d = distance(point, candidate.cells[j].odom_point);
                        if (d > std::min(2 * error, profile->stable_residual_m)) continue;
                        if (std::abs(d - nearest) < 1e-10) ambiguous = true;
                        else if (d < nearest) {
                            best = j;
                            nearest = d;
                            ambiguous = false;
                        }
                    }
                }
                if (ambiguous) {
                    unresolved = true;
                    continue;
                }
                if (best == candidate.cells.size()) {
                    const Point p = odom.inverse(point);
                    const auto local_cell = local.cell_at(p);
                    if (anchor_cells.count(local_cell) || !by_odom_cell.emplace(bin, best).second) continue;
                    anchor_cells.insert(local_cell);
                    if (!frame_anchor) frame_anchor = std::make_shared<const Transform>(odom);
                    candidate.cells.push_back({basis.anchor_id, local_cell, p, point, target_world, frame_anchor, {}, {}});
                    candidate.cells.back().tangent = tangent;
                }
                auto& cell = candidate.cells[best];
                if (cell.last_hit == scan.key.ros_stamp_ns || cell.confirmed) continue;
                const auto observation = observe_surface(cell, point, beam.origin_odom, tangent, *profile,
                                                         s.independent_frame + 1, scored);
                // An incompatible beam cannot mask a later valid hit or
                // suppress settlement of a missed candidate in this scan.
                if (scored && observation == SurfaceObservation::incompatible) continue;
                cell.last_hit = scan.key.ros_stamp_ns;
                // Both bearings refer to exactly the same surface point.
                const View view{beam.origin_odom, cell.odom_point, error + distance(point, cell.odom_point)};
                auto& sample = samples[pos];
                sample.cell = best;
                sample.qualified = qualified_hit;
                if (!cell.first_view) cell.first_view = view;
                sample.first_ready = observation == SurfaceObservation::ready;
                // A changed bearing strengthens the same surface association;
                // static observations can already confirm it independently.
                sample.second_ready = distinct_views(*cell.first_view, view);
            }
            // Two adjacent measured rays in this uniquely associated contour
            // each repeated at a fixed odom cell. They certify their local
            // segment even when the distant end fails the whole-contour fit.
            for (std::size_t pos = 0; pos < samples.size(); ++pos) {
                const auto& sample = samples[pos];
                if (!sample.first_ready) continue;
                auto& cell = candidate.cells[sample.cell];
                const auto corroborates = [&](const Sample& neighbour) {
                    return neighbour.established || (sample.cell != neighbour.cell && neighbour.first_ready);
                };
                const bool proved = sample.qualified || (pos && corroborates(samples[pos - 1])) ||
                    (pos + 1 < samples.size() && corroborates(samples[pos + 1]));
                if (!proved) continue;
                cell.confirmed = true;
                auto& support_id = candidate.support_ids[cell.anchor];
                if (support_id.empty()) {
                    if (identity == std::numeric_limits<std::uint64_t>::max())
                        throw std::overflow_error("cell support identity exhausted");
                    support_id = "c" + std::to_string(++identity);
                    supports.emplace(support_id, CellSupport{{cell.anchor, {s.size, {}, {}}},
                                                    profile->profile_id, profile->evidence_digest});
                }
                if (!supports.count(support_id)) supports.emplace(support_id, s.supports.at(support_id));
                auto& support = supports.at(support_id).member.geometry;
                // A later track can confirm another endpoint in an already owned
                // anchor cell. Keep its original geometry and single confidence.
                if (std::find(support.local_cells.begin(), support.local_cells.end(), cell.local_cell)
                    != support.local_cells.end()) {
                    if (unique_cells) {
                        cell.units = 0;
                        continue;
                    }
                    repeated_cells = true;
                }
                support.local_cells.push_back(cell.local_cell);
                support.local_endpoints.push_back(cell.local_point);
                if (scored) {
                    const auto& pose = *cell.odom_anchor;
                    const Point t{pose.c * cell.tangent.x + pose.s * cell.tangent.y,
                                  pose.c * cell.tangent.y - pose.s * cell.tangent.x};
                    scores.edit(support_id)[cell.local_cell] = {cell.units, t};
                    cell.units = 0;
                }
                changed_supports.insert(support_id);
            }
            for (const auto& [owner, id] : candidate.support_ids) {
                (void)owner;
                bound.insert(id);
            }
            if (!bound.empty() && (contour || !changed_supports.empty())) {
                tracker.bind_support(id, {bound.begin(), bound.end()}, !changed_supports.empty());
                reserved.insert(bound.begin(), bound.end());
            }
        }
        // A real hit without a usable contour still masks free space in
        // this preview. It can credit an existing member but cannot create one.
        if (adaptive) {
            for (const auto& track : tracks.beams)
                for (auto index : track.second) hits_by_index.erase(index);
            for (const auto& entry : hits_by_index) {
                const auto point = *entry.second->endpoint_odom;
                const auto target = s.projection.cell_at(world(point));
                if (scored) credit(point, target, {});
                candidate_world.insert(target);
            }
        }
        if (independent && profile) revoke_crossed(candidates, scan, *profile, s.size);
        // Every candidate is visited for display, so settle it here at the
        // independent frame frontier. No clock or physical sequence gap votes.
        if (scored) {
            for (auto& entry : candidates) {
                for (auto& cell : entry.second.cells) {
                    if (cell.confirmed || cell.last_hit == scan.key.ros_stamp_ns) continue;
                    cell.units = std::max(0, cell.units - (cell.crossed ? 2 : 1));
                    cell.crossed = false;
                }
            }
            for (auto& cell : residual.cells) candidates[0].cells.push_back(std::move(cell));
        }
        for (auto it = candidates.begin(); it != candidates.end();) {
            auto& cells = it->second.cells;
            cells.erase(std::remove_if(cells.begin(), cells.end(), [&](const CandidateCell& cell) {
                if (scored) return !cell.confirmed && !cell.units;
                return independent && !cell.confirmed && !cell.first_view && cell.last_hit != scan.key.ros_stamp_ns;
            }), cells.end());
            for (const auto& cell : cells)
                if ((cell.first_view || cell.units) && !cell.confirmed) candidate_world.insert(cell.display_cell);
            if (cells.empty()) it = candidates.erase(it);
            else ++it;
        }
        const bool candidate_change = candidate_world != s.candidate_world;
        // A crossing can trim the same support that gains new cells in this scan.
        // Publish its final geometry once, after both operations have completed.
        batch.supports.reserve(removed.size() + supports.size());
        for (const auto& id : removed) batch.supports.push_back({id, std::nullopt});
        for (const auto& [id, support] : supports) batch.supports.push_back({id, support.member});
        mark(&CellFrameTiming::candidates_ms);
        if (!s.raster.commit(batch)) return {StableFrameStatus::stale_cut, geometry.status, unresolved};
        mark(&CellFrameTiming::raster_ms);
        for (const auto& id : removed) s.supports.erase(id);
        for (const auto& [id, support] : supports) {
            (void)support;
            s.supports.erase(id);
        }
        s.supports.merge(supports);
        s.repeated_cells = repeated_cells;
        if (scored) scores.publish(s.scores, removed);
        s.scored = scored;
        s.last_sequence = scan.key.sequence;
        if (scan.depth) {
            if (!s.depth) s.depth.emplace();
            for (auto it=changes.begin();it!=changes.end();) {
                const auto old=s.depth->find(it->first);
                if (old!=s.depth->end()) {
                    if (old->second!=it->second) {
                        depth_changed=true;
                        old->second=it->second;
                    }
                    it=changes.erase(it);
                } else ++it;
            }
            depth_changed |= !changes.empty();
            s.depth->merge(changes);
            s.depth_dirty |= depth_changed;
        }
        s.display_dirty |= depth_changed || candidate_change || s.raster.current().content_changed;
        s.candidate_world.swap(candidate_world);
    } catch (const CandidateTraversalLimit&) {
        return {StableFrameStatus::capacity, geometry.status, unresolved, "candidate_ray"};
    } catch (const ProjectionLimit&) {
        return {StableFrameStatus::capacity, geometry.status, unresolved, "projection"};
    } catch (const CoverageLimit&) {
        return {StableFrameStatus::capacity, geometry.status, unresolved, "raster_extent"};
    }
    ++s.evidence_revision;
    if (depth_changed || s.raster.current().content_changed) s.persistent_revision = s.evidence_revision;
    s.tracker.swap(tracker);
    s.free = std::move(free);
    s.candidates.swap(candidates);
    s.identity = identity;
    s.last_stamp = scan.key.ros_stamp_ns;
    s.independent_source = std::move(next_source);
    ++s.independent_frame;
    s.last_sample = scan.sample_steady_ns;
    s.last_received = scan.received_steady_ns;
    mark(&CellFrameTiming::state_ms);
    if (timing) timing->commit_ms = timing->raster_ms + timing->state_ms;
    if (timing) timing->total_ms = std::chrono::duration<double, std::milli>(Clock::now() - started).count();
    return {StableFrameStatus::applied, geometry.status, unresolved};
}

CellEvidenceBits CellEvidence::cell(Cell world) const noexcept {
    const auto evidence = state_->raster.cell_evidence(world);
    return {evidence.measured, evidence.inferred, state_->candidate_world.count(world) != 0 && !evidence.stable,
            evidence.stable};
}
CellSurfaceQuality CellEvidence::surface_quality(Cell world) const {
    CellSurfaceQuality quality;
    const auto& s = *state_;
    if (s.scored && s.raster.cell_evidence(world).stable) {
        const auto owners = s.raster.nearby_supports({world, {world.x+1, world.y+1}}, s.supports.size());
        if (owners) for (const auto& id : *owners) {
            const auto& member = s.supports.at(id).member;
            const Transform pose(s.graph->anchors.at(member.anchor_id));
            const auto scores = s.scores.find(id);
            for (std::size_t i = 0; i < member.geometry.local_endpoints.size(); ++i) {
                if (!(s.projection.cell_at(pose.apply(member.geometry.local_endpoints[i])) == world)) continue;
                const auto cell = member.geometry.local_cells.at(i);
                const auto units = scores != s.scores.end() && scores->second.count(cell)
                    ? scores->second.at(cell).units : 6;
                quality.confidence = std::max(quality.confidence.value_or(0), units * .5);
            }
        }
    }
    for (const auto& [id, candidate] : state_->candidates) {
        (void)id;
        for (const auto& cell : candidate.cells) {
            if (cell.display_cell == world) {
                if (s.scored && !cell.confirmed && !s.raster.cell_evidence(world).stable)
                    quality.confidence = std::max(quality.confidence.value_or(0), cell.units * .5);
                std::size_t hits = 0;
                for (const auto& hit : cell.hits) hits += state_->independent_frame - hit.frame < 5;
                quality.recent_hits = std::max(quality.recent_hits, hits);
                quality.second_view_hits = std::max(quality.second_view_hits, cell.run.count);
            }
        }
    }
    return quality;
}
const RasterCommit& CellEvidence::raster() const noexcept { return state_->raster.current(); }
std::vector<RasterFreeTile> CellEvidence::free_tiles() const { return state_->raster.classified_free_tiles(); }
std::uint64_t CellEvidence::revision() const noexcept { return state_->raster.current().revision; }
std::uint64_t CellEvidence::persistent_revision() const noexcept { return state_->persistent_revision; }
std::uint64_t CellEvidence::evidence_revision() const noexcept { return state_->evidence_revision; }

std::vector<std::uint8_t> CellEvidence::persistent_pixels() const { return state_->raster.classified_pixels(); }

std::optional<std::vector<std::uint8_t>> CellEvidence::depth_pixels() const {
    if (!state_->depth) return {};
    const auto& grid=*state_->raster.current().grid;
    const auto lo=grid.extent.lower, hi=grid.extent.upper;
    std::vector<std::uint8_t> pixels(grid.pixels.size());
    for (const auto& [cell,value] : *state_->depth) {
        if (cell.x<lo.x || cell.x>=hi.x || cell.y<lo.y || cell.y>=hi.y)
            throw std::logic_error("depth outside committed lattice");
        pixels[(cell.y-lo.y)*(hi.x-lo.x)+cell.x-lo.x]=value;
    }
    return pixels;
}

const std::shared_ptr<const FixedGrid>& CellEvidence::display_grid() const {
    auto& s = *state_;
    if (!s.display_dirty && s.display) return s.display;
    const auto& occupied = *s.raster.current().grid;
    auto pixels = persistent_pixels();
    const auto width = occupied.extent.upper.x - occupied.extent.lower.x;
    for (const auto cell : s.candidate_world) {
        if (cell.x < occupied.extent.lower.x || cell.x >= occupied.extent.upper.x
            || cell.y < occupied.extent.lower.y || cell.y >= occupied.extent.upper.y) continue;
        auto& pixel = pixels[(cell.y - occupied.extent.lower.y) * width + cell.x - occupied.extent.lower.x];
        if (pixel != 4) pixel = 3;
    }
    if (s.depth_dirty || !s.display || !(s.display->extent == occupied.extent) || s.display->pixels != pixels) {
        s.display = std::make_shared<FixedGrid>(FixedGrid{occupied.extent, occupied.origin,
            s.display ? s.display->version + 1 : 1, std::move(pixels)});
    }
    s.depth_dirty = s.display_dirty = false;
    return s.display;
}

StableCheckpoint CellEvidence::capture_checkpoint() const {
    const auto& s = *state_;
    if (!s.graph || s.size != .03) throw std::logic_error("cell capture requires a committed 3cm owner");
    auto graph = *s.graph;
    graph.minimum_extent.reset();
    StableCheckpoint cp{std::move(graph), s.lattice_origin, s.raster.current().grid->extent, revision(),
        s.evidence_revision, s.identity, checksum(persistent_pixels()), {}, s.raster.classified_free_tiles(), {},
        s.raster.current().sampling == FreeSampling::center ? 4u : 3u, .03};
    for (const auto& [id, support] : s.supports) {
        StableSupport record{};
        record.member = support.member;
        record.profile_id = support.profile_id;
        record.evidence_digest = support.evidence_digest;
        cp.supports.emplace(id, std::move(record));
    }
    if (auto layer=depth_pixels()) return bind_depth(std::move(cp),persistent_pixels(),*layer);
    return cp;
}

std::unique_ptr<CellEvidence> CellEvidence::restore_checkpoint(const StableCheckpoint& cp, const StableGraphCut& loaded) {
    if (cp.format_version==5) {
        auto [lidar,depth]=split_checkpoint(cp);
        auto result=restore_checkpoint(lidar,loaded);
        auto& layer=result->state_->depth.emplace();
        const auto lo=cp.extent.lower;
        const auto width=cp.extent.upper.x-lo.x;
        for (std::int64_t i=0;i<static_cast<std::int64_t>(depth.size());++i)
            if (depth[i]) layer.emplace(Cell{lo.x+i%width,lo.y+i/width},depth[i]);
        return result;
    }
    if (!cp.cell_format() || cp.resolution_m != .03 || !cp.inferred_rays.empty()
        || !cp.graph.sequence || !loaded.sequence
        || cp.graph.anchors.empty() || !digest_valid(cp.graph.anchor_digest)
        || cp.graph.anchor_digest != loaded.anchor_digest || cp.graph.anchors.size() != loaded.anchors.size()
        || cp.graph.reference_generation.empty() || loaded.reference_generation.empty())
        throw std::invalid_argument("invalid cell checkpoint or graph identity");
    for (const auto& [id, pose] : cp.graph.anchors) {
        if (!loaded.anchors.count(id) || !same_pose(pose, loaded.anchors.at(id)))
            throw std::invalid_argument("loaded cell anchor differs from checkpoint");
    }
    auto result = std::make_unique<CellEvidence>(cp.lattice_origin, cp.extent, cp.resolution_m);
    auto& s = *result->state_;
    const FixedProjection local(.03, {0, 0});
    RasterBatch batch;
    //Compatible Rebuild v3 with its original geometry before verifying the saved cut.
    batch.sampling = cp.format_version == 3 ? FreeSampling::whole : FreeSampling::center;
    batch.anchor_poses = loaded.anchors;
    for (const auto& [id, support] : cp.supports) {
        std::uint64_t number = 0;
        if (id.size() < 2 || id[0] != 'c' || id[1] == '0') throw std::invalid_argument("invalid cell support id");
        const auto parsed = std::from_chars(id.data() + 1, id.data() + id.size(), number);
        if (parsed.ec != std::errc{} || parsed.ptr != id.data() + id.size() || !number || number > cp.support_high_water
            || support.profile_id.empty() || support.profile_id.size() > 128 || !digest_valid(support.evidence_digest))
            throw std::invalid_argument("invalid cell support metadata");
        const auto& geometry = support.member.geometry;
        if (geometry.resolution_m != .03 || geometry.local_cells.empty()
            || geometry.local_cells.size() != geometry.local_endpoints.size())
            throw std::invalid_argument("invalid cell support geometry");
        Cells seen;
        for (std::size_t i = 0; i < geometry.local_cells.size(); ++i) {
            const auto cell = geometry.local_cells[i];
            if (!(local.cell_at(geometry.local_endpoints[i]) == cell))
                throw std::invalid_argument("invalid cell support geometry");
            if (!seen.insert(cell).second) s.repeated_cells = true;
        }
        batch.supports.push_back({id, support.member});
        s.supports.emplace(id, CellSupport{support.member, support.profile_id, support.evidence_digest});
    }
    for (const auto& tile : cp.free_tiles) {
        if (!tile.source.empty() || (tile.layer != FreeLayer::measured && tile.layer != FreeLayer::inferred))
            throw std::invalid_argument("invalid cell free mask source");
        batch.free_tiles.push_back({tile.anchor_id, tile.tile_index, tile.mask, tile.layer});
    }
    s.raster.commit(batch);
    const auto actual = s.raster.classified_free_tiles();
    if (!(s.raster.current().grid->extent == cp.extent) || checksum(s.raster.classified_pixels()) != cp.raster_checksum
        || actual.size() != cp.free_tiles.size()) throw std::invalid_argument("cell raster differs from saved cut");
    for (const auto& tile : cp.free_tiles)
        if (s.raster.free_mask(tile.anchor_id, tile.tile_index, tile.layer) != std::optional<FreeMask>{tile.mask})
            throw std::invalid_argument("cell active mask changed during restore");
    s.graph = loaded;
    s.evidence_revision = s.persistent_revision = cp.evidence_revision;
    s.identity = cp.support_high_water;
    return result;
}

CellRuntimeCut CellEvidence::capture_runtime() const {
    const auto& s = *state_;
    if (s.depth_dirty) display_grid(); // freeze the matching display revision too
    auto cp = capture_checkpoint();
    cp.cut_revision = 0;
    auto data = std::make_shared<CellRuntimeCut::Data>();
    data->free = s.free;
    GeometryTracker tracker(s.tracker);
    data->tracker.swap(tracker);
    data->candidates = s.candidates;
    data->scored = s.scored;
    data->scores = s.scores;
    data->last_sequence = s.last_sequence;
    data->candidate_world = s.candidate_world;
    data->last_stamp = s.last_stamp;
    data->persistent_revision = s.persistent_revision;
    data->evidence_revision = s.evidence_revision;
    data->identity = s.identity;
    data->structural_checksum = checksum(encode_checkpoint(cp));
    data->independent_source = s.independent_source;
    data->independent_frame = s.independent_frame;
    data->last_sample = s.last_sample;
    data->last_received = s.last_received;
    data->display_dirty = s.display_dirty;
    data->display = s.display;
    data->minimum_extent = s.graph->minimum_extent;
    return CellRuntimeCut(std::move(data));
}

std::vector<std::uint8_t> CellRuntimeCut::encode(const CellRuntimeBinding& binding, std::size_t budget) const {
    if (!data_ || binding.map_id.empty() || binding.evidence_epoch.empty() || !digest_valid(binding.fixed_sha256))
        throw std::invalid_argument("invalid runtime binding");
    const auto& d = *data_;
    const auto free = d.free.encode_runtime(budget), tracker = d.tracker.encode_runtime(budget);
    //Compatible Keep the complete MVCEL2RT layout for unmarked and v1 tails.
    return runtime::encode(d.scored ? "MVCEL3RT" : "MVCEL2RT", budget, [&](auto& a) {
        a(binding, d.structural_checksum, free, tracker, d.candidates, d.candidate_world, d.last_stamp,
          d.persistent_revision, d.evidence_revision, d.identity, d.display_dirty, d.display,
          d.minimum_extent.has_value());
        if (d.minimum_extent) a(d.minimum_extent->lower, d.minimum_extent->upper);
        a(d.independent_frame, d.last_sample, d.last_received, d.independent_source);
        if (d.scored) {
            a(d.last_sequence, d.scores);
            for (const auto& entry : d.candidates)
                for (const auto& cell : entry.second.cells) a(cell.units);
        }
    });
}

std::unique_ptr<CellEvidence> CellEvidence::restore_checkpoint(const StableCheckpoint& cp, const StableGraphCut& loaded,
    const std::vector<std::uint8_t>& bytes, const CellRuntimeBinding& expected, std::size_t budget) {
    CellRuntimeBinding binding;
    CellRuntimeCut::Data d;
    runtime::Bytes free, tracker;
    bool extent = false;
    d.scored = bytes.size() >= 8 && std::equal(bytes.begin(), bytes.begin()+8, "MVCEL3RT");
    if (expected.scored && d.scored != *expected.scored)
        throw std::invalid_argument("runtime surface semantics mismatch");
    runtime::decode(bytes, d.scored ? "MVCEL3RT" : "MVCEL2RT", budget, [&](auto& a) {
        a(binding, d.structural_checksum, free, tracker);
        a(d.candidates);
        a(d.candidate_world, d.last_stamp,
          d.persistent_revision, d.evidence_revision, d.identity, d.display_dirty, d.display, extent);
        if (extent) {
            d.minimum_extent.emplace();
            a(d.minimum_extent->lower, d.minimum_extent->upper);
        }
        a(d.independent_frame, d.last_sample, d.last_received, d.independent_source);
        if (d.scored) {
            a(d.last_sequence, d.scores);
            for (auto& entry : d.candidates)
                for (auto& cell : entry.second.cells) a(cell.units);
        }
    });
    if (binding.map_id != expected.map_id || binding.content_generation != expected.content_generation
        || binding.watermark != expected.watermark || binding.fixed_sha256 != expected.fixed_sha256
        || binding.evidence_epoch != expected.evidence_epoch || binding.map_id.empty()
        || binding.evidence_epoch.empty() || !digest_valid(binding.fixed_sha256))
        throw std::invalid_argument("runtime binding mismatch");
    auto normalized = cp;
    normalized.cut_revision = 0;
    if (d.structural_checksum != checksum(encode_checkpoint(normalized)) || d.evidence_revision != cp.evidence_revision
        || d.identity != cp.support_high_water || d.persistent_revision > d.evidence_revision
        || loaded.reference_generation != cp.graph.reference_generation || loaded.sequence != cp.graph.sequence
        // A track can stay visible for max_frames after leaving the current set.
        || (!d.scored && d.candidates.size() > GeometryLimits{}.max_tracks * (GeometryLimits{}.max_frames + 1)))
        throw std::invalid_argument("runtime fixed-cut mismatch");
    if (d.independent_frame > d.evidence_revision
        || (d.independent_frame && (!d.independent_source || !d.last_stamp)))
        throw std::invalid_argument("runtime independent scan frontier invalid");
    for (const auto& [id, scores] : d.scores) {
        if (!cp.supports.count(id)) throw std::invalid_argument("missing confidence support");
        const auto& cells = cp.supports.at(id).member.geometry.local_cells;
        const Cells valid(cells.begin(), cells.end());
        for (const auto& [cell, score] : scores) {
            const auto norm = dot(score.tangent, score.tangent);
            if (!valid.count(cell) || score.units <= 2 || score.units > 10 ||
                (norm && (norm < .5 || norm > 1.5)))
                throw std::invalid_argument("invalid stable confidence");
        }
    }
    for (const auto& [id, candidate] : d.candidates) {
        if (!d.scored && (!id || candidate.missing_frames > GeometryLimits{}.max_frames))
            throw std::invalid_argument("runtime candidate bounds");
        for (const auto& cell : candidate.cells) {
            if (d.scored && (cell.units < 0 || cell.units > 10 || (!cell.confirmed && !cell.units)
                             || (!id && (cell.confirmed || cell.units > 2))))
                throw std::invalid_argument("invalid candidate confidence");
            if (!cp.graph.anchors.count(cell.anchor) || !cell.odom_anchor || !d.last_stamp
               || cell.last_hit > *d.last_stamp || cell.run.first_stamp > *d.last_stamp
               || (cell.run.count && !cell.run.sample)
               || (cell.first_view && cell.first_view->error < 0) || (cell.run.sample && cell.run.sample->error < 0))
                throw std::invalid_argument("runtime candidate invalid");
            if (cell.hits.size() > 5) throw std::invalid_argument("runtime hit window capacity");
            const auto tangent_norm = dot(cell.tangent, cell.tangent);
            if (cell.run.count > 3 || (!cell.hits.empty() && (tangent_norm < .5 || tangent_norm > 1.5)))
                throw std::invalid_argument("runtime surface statistics invalid");
            std::uint64_t previous = 0;
            for (const auto& hit : cell.hits) {
                if (!hit.frame || hit.frame <= previous || hit.frame > d.independent_frame)
                    throw std::invalid_argument("runtime hit window order");
                previous = hit.frame;
            }
        }
        for (const auto& [anchor, support] : candidate.support_ids) {
            if (!cp.graph.anchors.count(anchor) || !cp.supports.count(support))
                throw std::invalid_argument("runtime candidate support mismatch");
        }
    }
    if (d.display) {
        const auto& g = *d.display;
        const auto width = g.extent.upper.x - g.extent.lower.x, height = g.extent.upper.y - g.extent.lower.y;
        if (width <= 0 || height <= 0 || width > 10'000'000 / height
           || g.pixels.size() != static_cast<std::size_t>(width * height)
           || std::any_of(g.pixels.begin(), g.pixels.end(), [](auto p) { return p > 4; }))
            throw std::invalid_argument("runtime cached display invalid");
    }
    d.free = FreeEvidence::restore_runtime(free, budget);
    auto restored_tracker = GeometryTracker::restore_runtime(tracker, budget);
    d.tracker.swap(restored_tracker);
    auto result = restore_checkpoint(cp, loaded);
    auto& s = *result->state_;
    s.free = std::move(d.free);
    s.tracker.swap(d.tracker);
    s.candidates = std::move(d.candidates);
    s.scored = d.scored;
    s.scores = std::move(d.scores);
    s.last_sequence = d.last_sequence;
    s.candidate_world = std::move(d.candidate_world);
    s.last_stamp = d.last_stamp;
    s.persistent_revision = d.persistent_revision;
    s.evidence_revision = d.evidence_revision;
    s.identity = d.identity;
    s.independent_source = std::move(d.independent_source);
    s.independent_frame = d.independent_frame;
    s.last_sample = d.last_sample;
    s.last_received = d.last_received;
    s.display_dirty = d.display_dirty;
    s.display = std::move(d.display);
    s.graph->minimum_extent = d.minimum_extent;
    return result;
}
}  // namespace minimal_vehicle::native
