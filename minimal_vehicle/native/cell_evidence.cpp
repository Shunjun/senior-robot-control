#include "cell_evidence.hpp"
#include "runtime_codec.hpp"

#include <algorithm>
#include <charconv>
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
    // 按横坐标再按纵坐标排列栅格。
    bool operator()(Cell a, Cell b) const noexcept { return a.x < b.x || (a.x == b.x && a.y < b.y); }
};
using Cells = std::set<Cell, CellOrder>;
using Masks = std::map<Cell, FreeMask, CellOrder>;

struct Transform {
    // 初始化零平移、零旋转的恒等变换。
    Transform() : p{{0,0},0}, c(1), s(0) {}
    // 按固定顺序读写位姿与缓存的三角函数值。
    template<class A> void runtime_fields(A& a) { a(p.translation,p.yaw,c,s); }
    // 保存锚点位姿并预计算旋转系数。
    explicit Transform(AnchorPose2D p) : p(p), c(std::cos(p.yaw)), s(std::sin(p.yaw)) {}
    // 将局部点旋转平移到外部坐标系。
    Point apply(Point a) const { return {p.translation.x + c * a.x - s * a.y, p.translation.y + s * a.x + c * a.y}; }
    // 先扣除平移，再用逆旋转还原局部点。
    Point inverse(Point a) const {
        const auto x = a.x - p.translation.x, y = a.y - p.translation.y;
        return {c * x + s * y, -s * x + c * y};
    }
    AnchorPose2D p;
    double c, s;
};

// 计算两点间的平面直线距离。
double distance(Point a, Point b) { return std::hypot(a.x - b.x, a.y - b.y); }
// 逐项精确比较平移和航向以识别锚点变化。
bool same_pose(AnchorPose2D a, AnchorPose2D b) {
    return a.translation.x == b.translation.x && a.translation.y == b.translation.y && a.yaw == b.yaw;
}
// 按瓦片边长向下整除，使负坐标归入正确瓦片。
std::int64_t tile_axis(std::int64_t value) { return value / free_tile_side - (value % free_tile_side < 0); }
// 按瓦片聚合单元并置位对应的局部掩码。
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
    // 归档视点原点、命中点和误差界。
    template<class A> void runtime_fields(A& a) { a(origin,point,error); }
};

// 将测距、位姿和扫描畸变折算为给定距离处的误差。
double error_at(const GeometryProfile& p, double range) {
    constexpr double pi = 3.14159265358979323846;
    return p.range_sigma_m + p.odom_translation_error_m
        + 2 * range * std::sin(std::min(pi, p.odom_yaw_error_rad) / 2) + p.max_scan_distortion_m;
}

// 比较视线夹角和两侧角误差之和，判断视角能否区分。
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

    // 保存观测样本、起始时间和连续帧数。
    template<class A> void runtime_fields(A& a) { a(sample,first_stamp,count); }

    // 视角显著变化时重开计数窗口，帧数与跨度均达标才通过。
    bool observe(const View& view, const GeometryScan& scan, const GeometryProfile& profile) {
        const auto stamp = scan.key.ros_stamp_ns;
        if (!sample || distinct_views(*sample, view)) {
            sample = view;
            first_stamp = stamp;
            count = 0;
        }
        ++count;
        return count >= profile.min_independent_frames
            && stamp - first_stamp >= static_cast<std::uint64_t>(std::ceil(profile.min_span_s * 1e9));
    }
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
    // 读写候选单元的位置、锚点变换、视角历史和确认状态。
    template<class A> void runtime_fields(A& a) { a(anchor,local_cell,local_point,odom_point,display_cell,odom_anchor,first_view,run,confirmed,last_hit); }
};
struct Candidate {
    std::vector<CandidateCell> cells;
    std::map<std::string, std::string> support_ids;
    std::size_t missing_frames = 0;
    // 归档候选集合、关联支撑编号和连续缺帧数。
    template<class A> void runtime_fields(A& a) { a(cells,support_ids,missing_frames); }
};
using Candidates = std::map<std::uint64_t, Candidate>;

// The square belongs to the original anchor. A finite hit must cross its
// interior and land beyond its exit by more than the observation error.
// 裁剪射线与单元的交段，要求穿过内部且末端留有误差余量。
bool penetrates(RaySegment ray, Cell square, double size, double margin) {
    const double length = distance(ray.origin, ray.endpoint);
    if (length <= margin) return false;
    double enter = 0, leave = 1;
    // 沿单轴收紧射线进入和离开单元的参数区间。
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

// 按空间分箱筛选候选单元，撤销被有效射线穿透的观测。
void revoke_crossed(Candidates& candidates, const GeometryScan& scan, const GeometryProfile& profile,
                    double size) {
    struct Probe {
        CandidateCell* cell;
        const Transform* anchor;
        bool crossed = false;
        bool nearby_hit = false;
    };
    std::vector<Probe> probes;
    // The coarse lattice is only a lookup accelerator. Include every bin
    // touching the original square or its adjacent-cell jitter envelope.
    const double width = 16 * size, padding = 3 * size;
    const FixedProjection bins(width, {0, 0});
    std::map<Cell, std::vector<std::size_t>, CellOrder> buckets;
    for (auto& [id, candidate] : candidates) {
        for (auto& cell : candidate.cells) {
            if (!cell.first_view || cell.confirmed || cell.last_hit == scan.key.ros_stamp_ns) continue;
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
    for (const auto& beam : scan.beams) {
        if (beam.kind != BeamKind::hit || !beam.endpoint_odom) continue;
        const auto end = *beam.endpoint_odom;
        const auto range = distance(beam.origin_odom, end);
        const auto margin = error_at(profile, range);
        if (detail::evidence_cells({beam.origin_odom, end}, width, path) != FrameStatus::applied)
            throw std::length_error("candidate ray traversal capacity");
        for (const auto bin : path) {
            const auto bucket = buckets.find(bin);
            if (bucket == buckets.end()) continue;
            for (const auto index : bucket->second) {
                auto& p = probes[index];
                if (distance(p.cell->odom_point, end) <= std::min(padding, margin)) p.nearby_hit = true;
                if (p.crossed || p.nearby_hit) continue;
                p.crossed = penetrates({p.anchor->inverse(beam.origin_odom), p.anchor->inverse(end)},
                    p.cell->local_cell, size, margin + p.cell->first_view->error);
            }
        }
    }
    for (const auto& p : probes) {
        if (p.crossed && !p.nearby_hit) p.cell->first_view.reset();
    }
}
struct CellSupport {
    AnchoredSupport member;
    std::string profile_id;
    std::string evidence_digest;
};
using Supports = std::map<std::string, CellSupport>;

// 逐字节异或并乘以固定质数计算内容校验值。
std::uint64_t checksum(const std::vector<std::uint8_t>& pixels) {
    std::uint64_t value = 14695981039346656037ull;
    for (auto byte : pixels) value = (value ^ byte) * 1099511628211ull;
    return value;
}
// 要求摘要恰好由六十四个小写十六进制字符组成。
bool digest_valid(const std::string& value) {
    return value.size() == 64 && value.find_first_not_of("0123456789abcdef") == std::string::npos;
}
}  // namespace

// 按顺序归档网格边界、原点和像素等显示数据。
template<class A> void runtime_fields(A& a, FixedGrid& grid) {
    a(grid.extent.lower,grid.extent.upper,grid.origin,grid.version,grid.pixels);
}

struct CellRuntimeCut::Data {
    FreeEvidence free{.03,FreeEvidence::Mode::cells};
    GeometryTracker tracker;
    Candidates candidates;
    Cells candidate_world;
    std::optional<std::uint64_t> last_stamp;
    std::uint64_t persistent_revision=0, evidence_revision=0, identity=0, structural_checksum=0;
    bool display_dirty=true;
    std::shared_ptr<const FixedGrid> display;
    std::optional<RasterExtent> minimum_extent;
};

struct CellEvidence::State {
    // 以相同原点和分辨率初始化投影、栅格及空闲证据。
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
    std::optional<std::uint64_t> last_stamp;
    std::uint64_t persistent_revision = 0;
    std::uint64_t evidence_revision = 0;
    std::uint64_t identity = 0;
    mutable bool display_dirty = true;
    mutable std::shared_ptr<const FixedGrid> display;
};

// 创建指定范围和分辨率的独立单元证据状态。
CellEvidence::CellEvidence(Point origin, RasterExtent extent, double resolution_m)
    : state_(std::make_unique<State>(origin, extent, resolution_m)) {}
// 释放持有的栅格、跟踪器和候选状态。
CellEvidence::~CellEvidence() = default;

// 拒绝旧修订或缺失锚点的图，提交投影变化后按参考系或位姿变化清空临时证据。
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
    batch.anchor_poses = graph.anchors;
    batch.minimum_extent = graph.minimum_extent;
    if (!s.raster.commit(batch)) return false;
    if (s.raster.current().content_changed) s.persistent_revision = ++s.evidence_revision;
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

// 核对帧基准，联合空闲射线与几何跟踪更新候选和稳定支撑，栅格提交后发布新状态。
StableFrameResult CellEvidence::consume(std::uint64_t expected, const StableBasis& basis,
                                      const GeometryScan& scan, const GeometryProfile* profile,
                                      std::uint64_t now, bool historical_deadline) {
    static_assert(std::is_nothrow_move_assignable_v<FreeEvidence>);
    auto& s = *state_;
    if (expected != revision() || !s.graph || basis.graph_sequence != s.graph->sequence
        || !s.graph->anchors.count(basis.anchor_id))
        return {StableFrameStatus::stale_cut, GeometryStatus::non_independent, false};
    if (s.last_stamp && scan.key.ros_stamp_ns <= *s.last_stamp)
        return {StableFrameStatus::duplicate, GeometryStatus::non_independent, false};
    if (s.evidence_revision == std::numeric_limits<std::uint64_t>::max()) throw std::overflow_error("evidence exhausted");

    auto tracker = s.tracker;
    auto free = s.free;
    auto candidates = s.candidates;
    // Stage only edited support records. Unrelated archived geometry is not
    // copied on every scan; node transfer publishes edits after raster commit.
    Supports supports;
    auto identity = s.identity;
    CellTrackFrame tracks;
    const auto geometry = tracker.update(scan, profile, now, historical_deadline, &tracks);
    const auto& graph = *s.graph;
    const Transform anchor(graph.anchors.at(basis.anchor_id)), odom(basis.odom_basis);
    // 经里程计锚点逆变换将点映射到地图。
    const auto world = [&](Point p) { return anchor.apply(odom.inverse(p)); };
    const FixedProjection local(s.size, {0, 0});
    RasterBatch batch;
    batch.expected_revision = s.raster.current().revision;
    FreeFrame frame{scan.key.ros_stamp_ns, scan.sample_steady_ns,
        {scan.key.source, graph.reference_generation, graph.anchor_digest, basis.anchor_id}, {}};
    std::vector<Cell> local_revocations;
    bool unresolved = false;
    try {
        std::optional<RasterExtent> extent;
        // 把观测点所在单元纳入本帧所需范围。
        const auto include = [&](Point p) {
            const auto cell = s.projection.cell_at(p);
            if (!extent) extent = RasterExtent{cell, {cell.x + 1, cell.y + 1}};
            extent->lower = {std::min(extent->lower.x, cell.x), std::min(extent->lower.y, cell.y)};
            extent->upper = {std::max(extent->upper.x, cell.x + 1), std::max(extent->upper.y, cell.y + 1)};
        };
        std::vector<Cell> path;
        for (const auto& beam : scan.beams) {
            if (!beam.endpoint_odom || (beam.kind != BeamKind::hit && beam.kind != BeamKind::clear)) continue;
            const auto origin = world(beam.origin_odom), endpoint = world(*beam.endpoint_odom);
            include(origin);
            include(endpoint);
            const RaySegment ray{odom.inverse(beam.origin_odom), odom.inverse(*beam.endpoint_odom)};
            if (beam.kind == BeamKind::clear) frame.clears.push_back(ray);
            else {
                frame.hits.push_back(ray);
                batch.transient_hits.push_back(s.projection.cell_at(endpoint));
                const double length = distance(origin, endpoint);
                if (length > 0 && length <= 5) {
                    const Point end{origin.x + 5 * (endpoint.x - origin.x) / length,
                                    origin.y + 5 * (endpoint.y - origin.y) / length};
                    const RaySegment tail{{endpoint.x - s.lattice_origin.x, endpoint.y - s.lattice_origin.y},
                                          {end.x - s.lattice_origin.x, end.y - s.lattice_origin.y}};
                    if (detail::evidence_cells(tail, s.size, path) != FrameStatus::applied)
                        throw std::length_error("tail traversal capacity");
                    batch.inferred_invalidations.insert(batch.inferred_invalidations.end(), path.begin(), path.end());
                    if (detail::evidence_cells({ray.endpoint, anchor.inverse(end)}, s.size, path) != FrameStatus::applied)
                        throw std::length_error("local tail traversal capacity");
                    local_revocations.insert(local_revocations.end(), path.begin(), path.end());
                }
            }
        }
        batch.minimum_extent = extent;
        free.revoke_inferred(local_revocations);
        // 将局部单元中心投到世界栅格，为空闲更新提供先验。
        const auto qualified = free.update(frame, [&](const AnchorScope&, Cell cell) {
            const Point p = anchor.apply({(cell.x + .5) * s.size, (cell.y + .5) * s.size});
            return s.raster.cell_evidence(s.projection.cell_at(p)).stable ? 5.0 : 0.0;
        });
        if (qualified.status != FrameStatus::applied)
            return {StableFrameStatus::capacity, geometry.status, false};
        free.revoke_inferred(local_revocations);
        // 将同一空闲层的单元打包成带锚点的瓦片编辑。
        const auto add_tiles = [&](const std::vector<Cell>& cells, FreeLayer layer) {
            for (const auto& [index, mask] : masks_of(cells)) {
                auto replacement = s.raster.free_mask(basis.anchor_id, index, layer).value_or(FreeMask{});
                for (std::size_t i = 0; i < mask.size(); ++i) replacement[i] |= mask[i];
                batch.free_tiles.push_back({basis.anchor_id, index, replacement, layer});
            }
        };
        add_tiles(qualified.measured, FreeLayer::measured);
        add_tiles(qualified.inferred_cells, FreeLayer::inferred);

        const std::set<std::string> removed(geometry.moved_support_ids.begin(), geometry.moved_support_ids.end());
        for (const auto& id : removed) {
            batch.supports.push_back({id, std::nullopt});
        }
        // An unmatched track can bridge a short occlusion in the display.
        // Its ID is never reused. Ambiguity, motion and source resets retire
        // the old identity immediately; a new track always starts new votes.
        const bool independent = geometry.status != GeometryStatus::non_independent;
        for (auto it = candidates.begin(); independent && it != candidates.end();) {
            auto& c = it->second;
            if (tracks.beams.count(it->first)) {
                ++it;
            } else if (tracks.continuous && (c.missing_frames ||
                       std::binary_search(tracks.unmatched.begin(), tracks.unmatched.end(), it->first))
                       && ++c.missing_frames <= GeometryLimits{}.max_frames) {
                ++it;
            } else {
                it = candidates.erase(it);
            }
        }
        Cells candidate_world;
        std::unordered_map<std::size_t, const GeometryBeam*> hits_by_index;
        for (const auto& beam : scan.beams) {
            if (beam.kind == BeamKind::hit && beam.endpoint_odom) hits_by_index.emplace(beam.index, &beam);
        }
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
                qualified_indices.insert(contour->beam_indices.begin(), contour->beam_indices.end());
            }
            const auto unmatched = std::numeric_limits<std::size_t>::max();
            struct Sample {
                std::size_t cell;
                bool first_ready = false;
                bool second_ready = false;
                bool qualified = false;
            };
            std::vector<Sample> samples(indices.size(), {unmatched});
            for (std::size_t pos = 0; pos < indices.size(); ++pos) {
                const auto index = indices[pos];
                const auto& beam = *hits_by_index.at(index);
                const auto point = *beam.endpoint_odom;
                const bool qualified_hit = qualified_indices.count(index) != 0;
                // Reacquisition after a window reset cannot create another
                // persistent contributor for an already-confirmed world cell.
                const auto target_world = s.projection.cell_at(world(point));
                if (s.raster.cell_evidence(target_world).stable) {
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
                const double error = error_at(*profile, distance(beam.origin_odom, point));
                for (auto x = bin.x - 1; x <= bin.x + 1; ++x) {
                    for (auto y = bin.y - 1; y <= bin.y + 1; ++y) {
                        const auto found = by_odom_cell.find({x, y});
                        if (found == by_odom_cell.end() || found->second >= previous_cells) continue;
                        const auto j = found->second;
                        const double d = distance(point, candidate.cells[j].odom_point);
                        if (d > std::min(2 * error, profile->stable_residual_m)) continue;
                        if (std::abs(d - nearest) < 1e-10) ambiguous = true;
                        else if (d < nearest) { best = j; nearest = d; ambiguous = false; }
                    }
                }
                if (ambiguous) { unresolved = true; continue; }
                if (best == candidate.cells.size()) {
                    const Point p = odom.inverse(point);
                    const auto local_cell = local.cell_at(p);
                    if (anchor_cells.count(local_cell) || !by_odom_cell.emplace(bin, best).second) continue;
                    anchor_cells.insert(local_cell);
                    if (!frame_anchor) frame_anchor = std::make_shared<const Transform>(odom);
                    candidate.cells.push_back({basis.anchor_id, local_cell, p, point, target_world, frame_anchor, {}, {}});
                }
                auto& cell = candidate.cells[best];
                if (cell.last_hit == scan.key.ros_stamp_ns || cell.confirmed) continue;
                cell.last_hit = scan.key.ros_stamp_ns;
                // Both bearings refer to exactly the same surface point.
                const View view{beam.origin_odom, cell.odom_point, error + distance(point, cell.odom_point)};
                auto& sample = samples[pos];
                sample.cell = best;
                sample.qualified = qualified_hit;
                if (!cell.first_view) {
                    sample.first_ready = cell.run.observe(view, scan, *profile);
                } else {
                    sample.first_ready = true;
                    if (distinct_views(*cell.first_view, view))
                        sample.second_ready = cell.run.observe(view, scan, *profile);
                    else cell.run = {};
                }
            }
            // Two adjacent measured rays in this uniquely associated contour
            // each repeated at a fixed odom cell. They certify their local
            // segment even when the distant end fails the whole-contour fit.
            for (std::size_t pos = 0; pos < samples.size(); ++pos) {
                const auto& sample = samples[pos];
                if (!sample.first_ready) continue;
                auto& cell = candidate.cells[sample.cell];
                // 要求相邻样本来自另一单元，且已满足当前所需的第一或第二视角条件。
                const auto corroborates = [&](const Sample& neighbour) {
                    return sample.cell != neighbour.cell &&
                        (sample.second_ready ? neighbour.second_ready : neighbour.first_ready);
                };
                const bool proved = sample.qualified || (pos && corroborates(samples[pos - 1])) ||
                    (pos + 1 < samples.size() && corroborates(samples[pos + 1]));
                if (!proved) continue;
                if (!cell.first_view) {
                    cell.first_view = cell.run.sample;
                    cell.run = {};
                    continue;
                }
                if (!sample.second_ready) continue;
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
                support.local_cells.push_back(cell.local_cell);
                support.local_endpoints.push_back(cell.local_point);
                changed_supports.insert(support_id);
            }
            for (const auto& id : changed_supports) batch.supports.push_back({id, supports.at(id).member});
            for (const auto& [owner, id] : candidate.support_ids) { (void)owner; bound.insert(id); }
            if (!bound.empty() && (contour || !changed_supports.empty())) {
                tracker.bind_support(id, {bound.begin(), bound.end()}, !changed_supports.empty());
                reserved.insert(bound.begin(), bound.end());
            }
        }
        if (independent && profile) revoke_crossed(candidates, scan, *profile, s.size);
        std::size_t count = 0;
        for (auto it = candidates.begin(); it != candidates.end();) {
            auto& cells = it->second.cells;
            // 独立帧中剔除本次未命中且尚未取得首个有效视角的未确认单元。
            cells.erase(std::remove_if(cells.begin(), cells.end(), [&](const CandidateCell& cell) {
                return independent && !cell.confirmed && !cell.first_view && cell.last_hit != scan.key.ros_stamp_ns;
            }), cells.end());
            for (const auto& cell : cells)
                if (cell.first_view && !cell.confirmed) candidate_world.insert(cell.display_cell);
            count += cells.size();
            if (cells.empty()) it = candidates.erase(it);
            else ++it;
        }
        if (count > 100'000) throw std::length_error("cell candidate capacity");
        const bool candidate_change = candidate_world != s.candidate_world;
        if (!s.raster.commit(batch)) return {StableFrameStatus::stale_cut, geometry.status, unresolved};
        for (const auto& id : removed) s.supports.erase(id);
        for (const auto& [id, support] : supports) { (void)support; s.supports.erase(id); }
        s.supports.merge(supports);
        s.display_dirty |= candidate_change || s.raster.current().content_changed;
        s.candidate_world.swap(candidate_world);
    } catch (const std::length_error&) {
        return {StableFrameStatus::capacity, geometry.status, unresolved};
    }
    ++s.evidence_revision;
    if (s.raster.current().content_changed) s.persistent_revision = s.evidence_revision;
    s.tracker.swap(tracker);
    s.free = std::move(free);
    s.candidates.swap(candidates);
    s.identity = identity;
    s.last_stamp = scan.key.ros_stamp_ns;
    return {StableFrameStatus::applied, geometry.status, unresolved};
}

// 合并持久证据和候选层，稳定障碍优先于候选。
CellEvidenceBits CellEvidence::cell(Cell world) const noexcept {
    const auto evidence = state_->raster.cell_evidence(world);
    return {evidence.measured, evidence.inferred, state_->candidate_world.count(world) != 0 && !evidence.stable,
            evidence.stable};
}
// 借用最近一次已提交的栅格结果。
const RasterCommit& CellEvidence::raster() const noexcept { return state_->raster.current(); }
// 导出区分实测和推断来源的空闲瓦片。
std::vector<RasterFreeTile> CellEvidence::free_tiles() const { return state_->raster.classified_free_tiles(); }
// 读取当前栅格提交的修订号。
std::uint64_t CellEvidence::revision() const noexcept { return state_->raster.current().revision; }
// 取得最近一次持久内容变化对应的修订号。
std::uint64_t CellEvidence::persistent_revision() const noexcept { return state_->persistent_revision; }
// 取得单元证据更新进度。
std::uint64_t CellEvidence::evidence_revision() const noexcept { return state_->evidence_revision; }

// 导出不包含临时候选层的分类像素。
std::vector<std::uint8_t> CellEvidence::persistent_pixels() const { return state_->raster.classified_pixels(); }

// 缓存有效时直接复用，否则在持久像素上叠加候选并刷新显示网格。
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
    if (!s.display || !(s.display->extent == occupied.extent) || s.display->pixels != pixels) {
        s.display = std::make_shared<FixedGrid>(FixedGrid{occupied.extent, occupied.origin,
            s.display ? s.display->version + 1 : 1, std::move(pixels)});
    }
    s.display_dirty = false;
    return s.display;
}

// 核对图和分辨率后冻结第三版锚点、支撑和空闲证据。
StableCheckpoint CellEvidence::capture_checkpoint() const {
    const auto& s = *state_;
    if (!s.graph || s.size != .03) throw std::logic_error("v3 capture requires a committed 3cm owner");
    auto graph = *s.graph;
    graph.minimum_extent.reset();
    StableCheckpoint cp{std::move(graph), s.lattice_origin, s.raster.current().grid->extent, revision(),
        s.evidence_revision, s.identity, checksum(persistent_pixels()), {}, s.raster.classified_free_tiles(), {}, 3, .03};
    for (const auto& [id, support] : s.supports) {
        StableSupport record{};
        record.member = support.member;
        record.profile_id = support.profile_id;
        record.evidence_digest = support.evidence_digest;
        cp.supports.emplace(id, std::move(record));
    }
    return cp;
}

// 检查版本和已加载图，重建支撑及空闲瓦片投影并核对恢复结果。
std::unique_ptr<CellEvidence> CellEvidence::restore_checkpoint(const StableCheckpoint& cp, const StableGraphCut& loaded) {
    if (cp.format_version != 3 || cp.resolution_m != .03 || !cp.inferred_rays.empty()
        || !cp.graph.sequence || !loaded.sequence
        || cp.graph.anchors.empty() || !digest_valid(cp.graph.anchor_digest)
        || cp.graph.anchor_digest != loaded.anchor_digest || cp.graph.anchors.size() != loaded.anchors.size()
        || cp.graph.reference_generation.empty() || loaded.reference_generation.empty()
        || cp.free_tiles.size() > 100'000 || cp.supports.size() > 100'000)
        throw std::invalid_argument("invalid v3 checkpoint or graph identity");
    for (const auto& [id, pose] : cp.graph.anchors) {
        if (!loaded.anchors.count(id) || !same_pose(pose, loaded.anchors.at(id)))
            throw std::invalid_argument("loaded v3 anchor differs from checkpoint");
    }
    auto result = std::make_unique<CellEvidence>(cp.lattice_origin, cp.extent, cp.resolution_m);
    auto& s = *result->state_;
    const FixedProjection local(.03, {0, 0});
    RasterBatch batch;
    batch.anchor_poses = loaded.anchors;
    for (const auto& [id, support] : cp.supports) {
        std::uint64_t number = 0;
        if (id.size() < 2 || id[0] != 'c' || id[1] == '0') throw std::invalid_argument("invalid v3 support id");
        const auto parsed = std::from_chars(id.data() + 1, id.data() + id.size(), number);
        if (parsed.ec != std::errc{} || parsed.ptr != id.data() + id.size() || !number || number > cp.support_high_water
            || support.profile_id.empty() || support.profile_id.size() > 128 || !digest_valid(support.evidence_digest))
            throw std::invalid_argument("invalid v3 support metadata");
        const auto& geometry = support.member.geometry;
        Cells covered;
        for (auto p : geometry.local_endpoints) covered.insert(local.cell_at(p));
        const Cells saved(geometry.local_cells.begin(), geometry.local_cells.end());
        if (geometry.resolution_m != .03 || saved.empty() || saved != covered || saved.size() != geometry.local_cells.size())
            throw std::invalid_argument("invalid v3 support geometry");
        batch.supports.push_back({id, support.member});
        s.supports.emplace(id, CellSupport{support.member, support.profile_id, support.evidence_digest});
    }
    for (const auto& tile : cp.free_tiles) {
        if (!tile.source.empty() || (tile.layer != FreeLayer::measured && tile.layer != FreeLayer::inferred))
            throw std::invalid_argument("invalid v3 free mask source");
        batch.free_tiles.push_back({tile.anchor_id, tile.tile_index, tile.mask, tile.layer});
    }
    s.raster.commit(batch);
    const auto actual = s.raster.classified_free_tiles();
    if (!(s.raster.current().grid->extent == cp.extent) || checksum(s.raster.classified_pixels()) != cp.raster_checksum
        || actual.size() != cp.free_tiles.size()) throw std::invalid_argument("v3 raster differs from saved cut");
    for (const auto& tile : cp.free_tiles)
        if (s.raster.free_mask(tile.anchor_id, tile.tile_index, tile.layer) != std::optional<FreeMask>{tile.mask})
            throw std::invalid_argument("v3 active mask changed during restore");
    s.graph = loaded;
    s.evidence_revision = s.persistent_revision = cp.evidence_revision;
    s.identity = cp.support_high_water;
    return result;
}

// 冻结固定结构校验值以及自由空间、跟踪和候选等运行时状态。
CellRuntimeCut CellEvidence::capture_runtime() const {
    const auto& s=*state_;
    auto cp=capture_checkpoint();cp.cut_revision=0;
    auto data=std::make_shared<CellRuntimeCut::Data>();
    data->free=s.free;GeometryTracker tracker(s.tracker);data->tracker.swap(tracker);data->candidates=s.candidates;
    data->candidate_world=s.candidate_world;data->last_stamp=s.last_stamp;
    data->persistent_revision=s.persistent_revision;data->evidence_revision=s.evidence_revision;
    data->identity=s.identity;data->structural_checksum=checksum(encode_checkpoint(cp));
    data->display_dirty=s.display_dirty;data->display=s.display;data->minimum_extent=s.graph->minimum_extent;
    return CellRuntimeCut(std::move(data));
}

// 验证绑定字段，在字节预算内编码子模块和冻结状态。
std::vector<std::uint8_t> CellRuntimeCut::encode(const CellRuntimeBinding& binding,std::size_t budget) const {
    if(!data_ || binding.map_id.empty() || binding.evidence_epoch.empty() || !digest_valid(binding.fixed_sha256))
        throw std::invalid_argument("invalid runtime binding");
    const auto& d=*data_;
    const auto free=d.free.encode_runtime(budget), tracker=d.tracker.encode_runtime(budget);
    // 按归档顺序写入绑定、校验值、子模块数据和可选边界。
    return runtime::encode("MVCELLRT",budget,[&](auto& a) {
        a(binding,d.structural_checksum,free,tracker,d.candidates,d.candidate_world,d.last_stamp,
          d.persistent_revision,d.evidence_revision,d.identity,d.display_dirty,d.display,
          d.minimum_extent.has_value());
        if(d.minimum_extent) a(d.minimum_extent->lower,d.minimum_extent->upper);
    });
}

// 核验地图绑定与结构校验值，恢复跟踪及候选缓存并检查显示数据。
std::unique_ptr<CellEvidence> CellEvidence::restore_checkpoint(const StableCheckpoint& cp,const StableGraphCut& loaded,
    const std::vector<std::uint8_t>& bytes,const CellRuntimeBinding& expected,std::size_t budget) {
    CellRuntimeBinding binding;CellRuntimeCut::Data d;runtime::Bytes free,tracker;bool extent=false;
    // 按编码顺序解出各模块字节及可选范围。
    runtime::decode(bytes,"MVCELLRT",budget,[&](auto& a) {
        a(binding,d.structural_checksum,free,tracker,d.candidates,d.candidate_world,d.last_stamp,
          d.persistent_revision,d.evidence_revision,d.identity,d.display_dirty,d.display,extent);
        if(extent) { d.minimum_extent.emplace();a(d.minimum_extent->lower,d.minimum_extent->upper); }
    });
    if(binding.map_id!=expected.map_id || binding.content_generation!=expected.content_generation
       || binding.watermark!=expected.watermark || binding.fixed_sha256!=expected.fixed_sha256
       || binding.evidence_epoch!=expected.evidence_epoch || binding.map_id.empty()
       || binding.evidence_epoch.empty() || !digest_valid(binding.fixed_sha256))
        throw std::invalid_argument("runtime binding mismatch");
    auto normalized=cp;normalized.cut_revision=0;
    if(d.structural_checksum!=checksum(encode_checkpoint(normalized)) || d.evidence_revision!=cp.evidence_revision
       || d.identity!=cp.support_high_water || d.persistent_revision>d.evidence_revision
       || loaded.reference_generation!=cp.graph.reference_generation || loaded.sequence!=cp.graph.sequence
       || d.candidates.size()>256 || d.candidate_world.size()>100'000)
        throw std::invalid_argument("runtime fixed-cut mismatch");
    std::size_t cells=0;
    for(const auto& [id,candidate]:d.candidates) {
        if(!id || candidate.missing_frames>GeometryLimits{}.max_frames || candidate.support_ids.size()>100'000)
            throw std::invalid_argument("runtime candidate bounds");
        for(const auto& cell:candidate.cells) {
            if(++cells>100'000 || !cp.graph.anchors.count(cell.anchor) || !cell.odom_anchor || !d.last_stamp
               || cell.last_hit>*d.last_stamp || cell.run.first_stamp>*d.last_stamp
               || (cell.run.count && !cell.run.sample)
               || (cell.first_view && cell.first_view->error<0) || (cell.run.sample && cell.run.sample->error<0))
                throw std::invalid_argument("runtime candidate invalid");
        }
        for(const auto& [anchor,support]:candidate.support_ids)
            if(!cp.graph.anchors.count(anchor) || !cp.supports.count(support))
                throw std::invalid_argument("runtime candidate support mismatch");
    }
    if(d.display) {
        const auto& g=*d.display;
        const auto width=g.extent.upper.x-g.extent.lower.x,height=g.extent.upper.y-g.extent.lower.y;
        if(width<=0 || height<=0 || width>10'000'000/height || g.pixels.size()!=static_cast<std::size_t>(width*height)
           // 识别超出五态编码范围的缓存像素。
           || std::any_of(g.pixels.begin(),g.pixels.end(),[](auto p){return p>4;}))
            throw std::invalid_argument("runtime cached display invalid");
    }
    d.free=FreeEvidence::restore_runtime(free,budget);
    auto restored_tracker=GeometryTracker::restore_runtime(tracker,budget);d.tracker.swap(restored_tracker);
    auto result=restore_checkpoint(cp,loaded);auto& s=*result->state_;
    s.free=std::move(d.free);s.tracker.swap(d.tracker);s.candidates=std::move(d.candidates);
    s.candidate_world=std::move(d.candidate_world);s.last_stamp=d.last_stamp;
    s.persistent_revision=d.persistent_revision;s.evidence_revision=d.evidence_revision;s.identity=d.identity;
    s.display_dirty=d.display_dirty;s.display=std::move(d.display);s.graph->minimum_extent=d.minimum_extent;
    return result;
}
}  // namespace minimal_vehicle::native
