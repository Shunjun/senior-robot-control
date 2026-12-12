#include "stable_evidence.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <type_traits>

namespace minimal_vehicle::native {
namespace {

constexpr auto resolution = free_cell_size_m;

struct CellOrder {
    // 按横坐标再按纵坐标排列世界单元。
    bool operator()(Cell a, Cell b) const noexcept {
        return a.x < b.x || (a.x == b.x && a.y < b.y);
    }
};

using Cells = std::set<Cell, CellOrder>;
using Masks = std::map<Cell, FreeMask, CellOrder>;
using Supports = std::map<std::string, StableSupport>;
using Bindings = std::vector<std::pair<std::uint64_t, std::string>>;

struct Transform {
    // 从锚点位姿缓存平移和旋转系数。
    explicit Transform(AnchorPose2D pose)
        : translation(pose.translation), c(std::cos(pose.yaw)), s(std::sin(pose.yaw)) {}

    // 将局部点转换到外部平面坐标系。
    Point apply(Point p) const {
        return {translation.x + c * p.x - s * p.y, translation.y + s * p.x + c * p.y};
    }

    // 将外部点逆变换到锚点局部坐标系。
    Point inverse(Point p) const {
        const auto x = p.x - translation.x;
        const auto y = p.y - translation.y;
        return {c * x + s * y, -s * x + c * y};
    }

    Point translation;
    double c;
    double s;
};

// 根据同一基准在里程计和地图中的位姿求对齐变换。
AnchorPose2D alignment(AnchorPose2D odom, AnchorPose2D map) {
    if (odom.translation.x == map.translation.x && odom.translation.y == map.translation.y
        && odom.yaw == map.yaw) {
        return {{0, 0}, 0};
    }
    //Compatible: rebase the zero pose in the same operation order as Python.
    constexpr double tau = 6.28318530717958647692;
    return {Transform(map).apply(Transform(odom).inverse({0, 0})),
            std::remainder(0.0 + map.yaw - odom.yaw, tau)};
}

// 限制浮点索引在可精确表示范围内再向下取整。
std::int64_t floor_index(double value) {
    if (!(std::abs(value) < 0x1p52)) {
        throw std::out_of_range("stable evidence coordinate exceeds supported range");
    }
    return static_cast<std::int64_t>(std::floor(value));
}

// 按分辨率量化局部坐标得到所属单元。
Cell local_cell(Point p) {
    return {floor_index(p.x / resolution), floor_index(p.y / resolution)};
}

// 对负坐标也向下取整得到瓦片索引。
std::int64_t tile_axis(std::int64_t cell) {
    return cell / free_tile_side - (cell % free_tile_side < 0);
}

struct Bounds {
    Point lower;
    Point upper;

    // 逐轴扩展边界以包含新点。
    void add(Point p) {
        lower = {std::min(lower.x, p.x), std::min(lower.y, p.y)};
        upper = {std::max(upper.x, p.x), std::max(upper.y, p.y)};
    }

    // 取边界两端中点作为包围盒中心。
    Point center() const {
        return {(lower.x + upper.x) / 2, (lower.y + upper.y) / 2};
    }
};

// 遍历点集计算最小轴对齐包围盒。
Bounds bounds_of(const std::vector<Point>& points) {
    Bounds bounds{points.front(), points.front()};
    for (auto point : points) {
        bounds.add(point);
    }
    return bounds;
}

// 将坐标边界映射为上界不含端点的晶格范围。
RasterExtent covered_extent(const FixedProjection& projection, Bounds bounds) {
    auto high = projection.cell_at(bounds.upper);
    return {projection.cell_at(bounds.lower), {high.x + 1, high.y + 1}};
}

// 选择采样步长，将摘要规模控制在三十二点以内。
std::size_t summary_stride(std::size_t size) {
    return std::max<std::size_t>(1, size / 32 + (size % 32 != 0));
}

// 判断参考点集中是否存在容差内的邻点。
bool within(Point a, const std::vector<Point>& others, double tolerance) {
    // 用欧氏距离检验一对点是否足够接近。
    return std::any_of(others.begin(), others.end(), [&](Point b) {
        return std::hypot(a.x - b.x, a.y - b.y) <= tolerance;
    });
}

// 双向检查抽样轮廓与已存摘要能否在容差内相互覆盖。
bool same_surface(const std::vector<Point>& world, const std::vector<Point>& summary, double tolerance) {
    for (std::size_t i = 0; i < world.size(); i += summary_stride(world.size())) {
        if (!within(world[i], summary, tolerance)) {
            return false;
        }
    }
    // 核实每个摘要点都能匹配当前轮廓。
    return std::all_of(summary.begin(), summary.end(), [&](Point p) {
        return within(p, world, tolerance);
    });
}

// 批量应用同一位姿变换并保持点序。
std::vector<Point> transformed(const std::vector<Point>& points, const Transform& pose) {
    std::vector<Point> result;
    result.reserve(points.size());
    for (auto p : points) {
        result.push_back(pose.apply(p));
    }
    return result;
}

struct Association {
    std::string support;
    bool ambiguous = false;
};

// 按轮廓范围查找邻近支撑并核对表面相似度，区分匹配和无法确定的情况。
Association associate(const std::vector<Point>& world, const GeometryProfile& profile,
                      const FixedRaster& raster, const FixedProjection& projection,
                      const Supports& supports, const StableGraphCut& graph) {
    auto bounds = bounds_of(world);
    const auto center = bounds.center();
    const auto aperture = std::hypot(bounds.upper.x - bounds.lower.x, bounds.upper.y - bounds.lower.y)
        + profile.motion_residual_m;
    bounds.add({bounds.lower.x - aperture, bounds.lower.y - aperture});
    bounds.add({bounds.upper.x + aperture, bounds.upper.y + aperture});
    const auto ids = raster.nearby_supports(covered_extent(projection, bounds));
    if (!ids) {
        return {{}, true};
    }
    Association result;
    for (const auto& id : *ids) {
        const auto& support = supports.at(id);
        auto summary = transformed(support.local_summary, Transform(graph.anchors.at(support.member.anchor_id)));
        if (summary.empty()) {
            continue;
        }
        if (same_surface(world, summary, profile.stable_residual_m)) {
            if (!result.support.empty()) {
                return {{}, true};
            }
            result.support = id;
            continue;
        }
        const auto other = bounds_of(summary).center();
        for (auto& p : summary) {
            p = {p.x + center.x - other.x, p.y + center.y - other.y};
        }
        if (same_surface(world, summary, profile.stable_residual_m)) {
            return {{}, true};
        }
    }
    return result;
}

// 把新稳定轮廓转换为锚点局部支撑并保留确认依据。
StableSupport new_support(const GeometryContour& contour, const std::vector<Point>& world,
                          const GeometryProfile& profile, const StableBasis& basis,
                          const Transform& map, std::uint64_t revision) {
    StableSupport result{{basis.anchor_id, {resolution, {}, {}}}, {}, contour.first_key,
                         contour.last_key, profile.profile_id, profile.evidence_digest, revision, revision};
    auto& geometry = result.member.geometry;
    Cells cells;
    for (std::size_t i = 0; i < world.size(); ++i) {
        const Point p = map.inverse(world[i]);
        geometry.local_endpoints.push_back(p);
        cells.insert(local_cell(p));
        if (i % summary_stride(world.size()) == 0) {
            result.local_summary.push_back(p);
        }
    }
    geometry.local_cells.assign(cells.begin(), cells.end());
    return result;
}

struct SupportPlan {
    Supports replacements;
    std::set<std::string> removals;
    Bindings proposed_bindings;
    bool unresolved = false;
};

// 安排移动支撑的移除并为稳定轮廓规划复用或新增支撑。
SupportPlan prepare_supports(const GeometryEvidence& evidence, const GeometryProfile* profile,
                             const StableBasis& basis, const StableGraphCut& graph,
                             const Transform& map, const Transform& align, const FixedRaster& raster,
                             const FixedProjection& projection, const Supports& supports,
                             std::uint64_t revision, std::uint64_t& next_id) {
    SupportPlan plan;
    for (const auto& id : evidence.moved_support_ids) {
        if (supports.find(id) != supports.end()) {
            plan.removals.insert(id);
        }
    }
    for (const auto& contour : evidence.stable) {
        if (!contour.support_ids.empty()) {
            continue;
        }
        const auto world = transformed(contour.odom_surface, align);
        auto match = associate(world, *profile, raster, projection, supports, graph);
        if (match.ambiguous) {
            plan.unresolved = true;
            continue;
        }
        if (match.support.empty()) {
            if (next_id == std::numeric_limits<std::uint64_t>::max()) {
                throw std::overflow_error("support identity exhausted");
            }
            match.support = "s" + std::to_string(++next_id);
            plan.replacements.emplace(match.support, new_support(contour, world, *profile, basis, map, revision));
        }
        plan.proposed_bindings.emplace_back(contour.local_track_id, std::move(match.support));
    }
    return plan;
}

// 将波束换到锚点局部坐标，按回波类型构造命中和清空路径。
FreeFrame prepare_rays(const GeometryScan& scan, const StableBasis& basis, const StableGraphCut& graph,
                       const Transform& map, const Transform& align, const FixedProjection& projection,
                       RasterBatch& batch) {
    const Transform odom(basis.odom_basis);
    FreeFrame frame{scan.key.ros_stamp_ns, scan.sample_steady_ns,
                    {scan.key.source, graph.reference_generation, graph.anchor_digest, basis.anchor_id}, {}};
    // 用长度前缀隔开几何身份中的可变长字段。
    const auto field = [](const std::string& value) { return std::to_string(value.size()) + ":" + value; };
    frame.geometry_id = field(scan.geometry_id) + field(scan.key.source_epoch)
        + field(scan.key.raw_gid) + field(scan.key.bridge_gid);
    std::optional<Bounds> bounds;
    for (const auto& beam : scan.beams) {
        if (!beam.endpoint_odom || (beam.kind != BeamKind::hit && beam.kind != BeamKind::clear)) {
            continue;
        }
        const Point a = map.apply(odom.inverse(beam.origin_odom));
        const Point b = map.apply(odom.inverse(*beam.endpoint_odom));
        if (!bounds) {
            bounds = Bounds{a, a};
        }
        bounds->add(a);
        bounds->add(b);
        const Point endpoint = align.apply(*beam.endpoint_odom);
        const RaySegment ray{map.inverse(align.apply(beam.origin_odom)), map.inverse(endpoint)};
        if (beam.kind == BeamKind::hit) {
            batch.transient_hits.push_back(projection.cell_at(endpoint));
            batch.world_hits.push_back({align.apply(beam.origin_odom), endpoint});
            frame.hits.push_back(ray);
        } else {
            frame.clears.push_back(ray);
        }
    }
    if (bounds) {
        batch.minimum_extent = covered_extent(projection, *bounds);
    }
    return frame;
}

// 把局部格中心映射到当前网格，按占据值选取初始置信度。
double initial_belief(Cell cell, const FixedGrid& grid, const Transform& anchor) {
    const auto point = anchor.apply({(static_cast<double>(cell.x) + .5) * resolution,
                                     (static_cast<double>(cell.y) + .5) * resolution});
    //Compatible: initial belief uses the old dense-cut origin, not lattice quantization.
    const auto offset = local_cell({point.x - grid.origin.x, point.y - grid.origin.y});
    const auto width = grid.extent.upper.x - grid.extent.lower.x;
    const auto height = grid.extent.upper.y - grid.extent.lower.y;
    if (offset.x < 0 || offset.y < 0 || offset.x >= width || offset.y >= height) {
        return 0;
    }
    return grid.pixels[static_cast<std::size_t>(offset.y * width + offset.x)]
        == static_cast<std::uint8_t>(OccupancyValue::occupied) ? 5 : 0;
}

// 按瓦片归组合格空闲格并设置对应位。
Masks observed_masks(const std::vector<Cell>& qualified) {
    Masks masks;
    for (const auto p : qualified) {
        const Cell tile{tile_axis(p.x), tile_axis(p.y)};
        const auto x = p.x - tile.x * free_tile_side;
        const auto y = p.y - tile.y * free_tile_side;
        const auto bit = static_cast<std::size_t>(y * free_tile_side + x);
        masks[tile][bit / 8] |= static_cast<std::uint8_t>(1u << (bit % 8));
    }
    return masks;
}

// 将空闲掩码合入批次，收集在世界网格中完整覆盖的单元。
Cells prepare_free_tiles(const Masks& masks, const StableBasis& basis, const StableGraphCut& graph,
                         const FixedRaster& raster, const FixedProjection& cut_projection,
                         bool have_supports, RasterBatch& batch) {
    Cells free_world;
    for (const auto& [index, mask] : masks) {
        auto replacement = raster.free_mask(basis.anchor_id, index, FreeLayer::measured).value_or(FreeMask{});
        for (std::size_t i = 0; i < replacement.size(); ++i) {
            replacement[i] |= mask[i];
        }
        batch.free_tiles.push_back({basis.anchor_id, index, replacement, FreeLayer::measured});
        if (have_supports) {
            const auto result = cut_projection.free_projection(
                {resolution, index, mask}, graph.anchors.at(basis.anchor_id));
            free_world.insert(result.free.begin(), result.free.end());
        }
    }
    return free_world;
}

// 检查空闲覆盖并裁去被清除的支撑单元，同步更新端点。
void remove_covered_supports(const Cells& free_world, const Supports& supports, const StableGraphCut& graph,
                             const FixedProjection& cut_projection, std::uint64_t revision,
                             SupportPlan& plan) {
    if (free_world.empty()) {
        return;
    }
    for (const auto& [id, support] : supports) {
        if (plan.removals.find(id) != plan.removals.end()) {
            continue;
        }
        const auto pose = graph.anchors.at(support.member.anchor_id);
        const auto& geometry = support.member.geometry;
        std::map<Cell, std::vector<Point>, CellOrder> endpoints;
        for (const auto p : geometry.local_endpoints) {
            endpoints[local_cell(p)].push_back(p);
        }
        Cells removed;
        for (const auto cell : geometry.local_cells) {
            auto projection = cut_projection.support_projection({resolution, {cell}, endpoints[cell]}, pose);
            // 判断投影格是否落在本次空闲集合中。
            if (std::all_of(projection.begin(), projection.end(), [&](Cell world) {
                    return free_world.find(world) != free_world.end();
                })) {
                removed.insert(cell);
            }
        }
        if (removed.empty()) {
            continue;
        }
        if (removed.size() == geometry.local_cells.size()) {
            plan.removals.insert(id);
            continue;
        }
        auto retained = support;
        retained.updated_revision = revision;
        auto& member = retained.member.geometry;
        member.local_cells.erase(std::remove_if(member.local_cells.begin(), member.local_cells.end(),
            // 剔除已撤销的局部支撑单元。
            [&](Cell c) { return removed.find(c) != removed.end(); }), member.local_cells.end());
        member.local_endpoints.erase(std::remove_if(member.local_endpoints.begin(), member.local_endpoints.end(),
            // 剔除落在已撤销格中的端点。
            [&](Point p) { return removed.find(local_cell(p)) != removed.end(); }), member.local_endpoints.end());
        const auto summary = std::min<std::size_t>(32, member.local_endpoints.size());
        retained.local_summary.assign(member.local_endpoints.begin(), member.local_endpoints.begin() + summary);
        plan.replacements.emplace(id, std::move(retained));
    }
}

// 结合已有占用关系和移除计划，为稳定轨迹准备支撑绑定。
void prepare_bindings(SupportPlan& plan, GeometryTracker& tracker, const GeometryEvidence& evidence) {
    const auto reserved = tracker.bound_support_ids();
    std::map<std::string, std::size_t> counts;
    for (const auto& item : plan.proposed_bindings) {
        ++counts[item.second];
    }
    for (const auto& [track, id] : plan.proposed_bindings) {
        if (counts.at(id) != 1 || std::binary_search(reserved.begin(), reserved.end(), id)) {
            plan.unresolved = true;
        } else if (plan.removals.find(id) != plan.removals.end()) {
            tracker.bind_support(track, {});
        } else {
            tracker.bind_support(track, {id});
        }
    }
    for (const auto& contour : evidence.stable) {
        auto retained = contour.support_ids;
        // 排除本批将要移除的支撑编号。
        retained.erase(std::remove_if(retained.begin(), retained.end(), [&](const auto& id) {
            return plan.removals.find(id) != plan.removals.end();
        }), retained.end());
        if (retained.size() != contour.support_ids.size()) {
            tracker.bind_support(contour.local_track_id, retained);
        }
    }
}

// 核对锚点摘要、表大小及每个键值对。
bool same_anchors(const StableGraphCut& saved, const StableGraphCut& loaded) {
    return saved.anchor_digest == loaded.anchor_digest && saved.anchors.size() == loaded.anchors.size()
        && std::equal(saved.anchors.begin(), saved.anchors.end(), loaded.anchors.begin(),
            // 逐项比较锚点编号和平面位姿。
            [](const auto& a, const auto& b) {
                const auto& left = a.second;
                const auto& right = b.second;
                return a.first == b.first && left.translation.x == right.translation.x
                    && left.translation.y == right.translation.y && left.yaw == right.yaw;
            });
}

// 逐字节计算栅格内容校验值。
std::uint64_t checksum(const FixedGrid& grid) {
    std::uint64_t value = 14695981039346656037ull;
    for (const auto byte : grid.pixels) {
        value = (value ^ byte) * 1099511628211ull;
    }
    return value;
}

// 比较两组空闲瓦片的数量和逐项内容。
bool same_tiles(const std::vector<RasterFreeTile>& a, const std::vector<RasterFreeTile>& b) {
    return a.size() == b.size() && std::equal(a.begin(), a.end(), b.begin(),
        // 核对锚点、瓦片索引、掩码、层和来源。
        [](const auto& left, const auto& right) {
            return left.anchor_id == right.anchor_id && left.tile_index == right.tile_index
                && left.mask == right.mask && left.layer == right.layer && left.source == right.source;
        });
}

// 检查支撑编号、所属锚点及几何记录，拒绝与检查点不一致的数据。
void validate_support(const std::string& id, const StableSupport& support, const StableCheckpoint& checkpoint) {
    std::uint64_t number = 0;
    if (id.size() < 2 || id[0] != 's') {
        throw std::invalid_argument("invalid checkpoint support identity");
    }
    const auto parsed = std::from_chars(id.data() + 1, id.data() + id.size(), number);
    if (parsed.ec != std::errc{} || parsed.ptr != id.data() + id.size()
        || number == 0 || id[1] == '0' || number > checkpoint.support_high_water
        || support.created_revision == 0 || support.updated_revision < support.created_revision
        || support.updated_revision > checkpoint.evidence_revision
        || support.first_key.ros_stamp_ns > support.last_key.ros_stamp_ns
        || support.local_summary.size() > 32 || support.profile_id.empty()
        || support.evidence_digest.size() != 64
        || support.evidence_digest.find_first_not_of("0123456789abcdef") != std::string::npos) {
        throw std::invalid_argument("invalid checkpoint support provenance");
    }
    const auto& geometry = support.member.geometry;
    Cells covered;
    for (const auto point : geometry.local_endpoints) {
        covered.insert(local_cell(point));
    }
    const Cells saved(geometry.local_cells.begin(), geometry.local_cells.end());
    if (geometry.resolution_m != resolution || saved.empty() || saved.size() != geometry.local_cells.size()
        || saved != covered || support.local_summary.empty()) {
        throw std::invalid_argument("invalid checkpoint support geometry");
    }
    for (const auto point : support.local_summary) {
        if (std::none_of(geometry.local_endpoints.begin(), geometry.local_endpoints.end(),
                // 检查端点集合中是否存在坐标完全相同的点。
                [&](Point p) { return p.x == point.x && p.y == point.y; })) {
            throw std::invalid_argument("checkpoint summary is not part of the support");
        }
    }
}

}  // namespace

struct StableEvidence::State {
    // 以固定原点和初始范围创建历史栅格与投影。
    State(Point origin, RasterExtent extent)
        : lattice_origin(origin), projection(resolution, origin), raster(resolution, origin, extent) {}

    Point lattice_origin;
    FixedProjection projection;
    FixedRaster raster;
    std::optional<StableGraphCut> graph;
    GeometryTracker tracker;
    FreeEvidence free;
    Supports supports;
    std::optional<std::uint64_t> last_stamp;
    std::uint64_t evidence_revision = 0;
    std::uint64_t persistent_revision = 0;
    std::uint64_t support_identity = 0;
};

// 分配独立的历史稳定证据状态。
StableEvidence::StableEvidence(Point lattice_origin, RasterExtent initial_extent)
    : state_(std::make_unique<State>(lattice_origin, initial_extent)) {}
// 释放栅格及其跟踪和支撑记录。
StableEvidence::~StableEvidence() = default;

// 在图已就绪时冻结修订、锚点、支撑及空闲瓦片。
StableCheckpoint StableEvidence::capture_checkpoint() const {
    const auto& state = *state_;
    if (!state.graph || !state.raster.current().grid) {
        throw std::logic_error("checkpoint requires a committed stable graph cut");
    }
    auto graph = *state.graph;
    graph.minimum_extent.reset();  // The raster's committed extent is authoritative.
    const auto& grid = *state.raster.current().grid;
    return {std::move(graph), state.lattice_origin, grid.extent, revision(), state.evidence_revision,
            state.support_identity, checksum(grid), state.supports, state.raster.classified_free_tiles(),
            state.raster.inferred_rays()};
}

// 核对已加载锚点，重建支撑、空闲和推断来源，验证投影结果后接管状态。
std::unique_ptr<StableEvidence> StableEvidence::restore_checkpoint(const StableCheckpoint& checkpoint,
                                                                   const StableGraphCut& loaded) {
    if (checkpoint.format_version > 2 || checkpoint.resolution_m != free_cell_size_m)
        throw std::invalid_argument("historical owner requires a 5cm v1/v2 checkpoint");
    if (checkpoint.graph.anchors.empty() || !same_anchors(checkpoint.graph, loaded)
        || checkpoint.graph.anchor_digest.size() != 64
        || checkpoint.graph.anchor_digest.find_first_not_of("0123456789abcdef") != std::string::npos
        || checkpoint.graph.reference_generation.empty() || loaded.reference_generation.empty()) {
        throw std::invalid_argument("loaded graph or checkpoint cut does not match");
    }
    auto candidate = std::make_unique<StableEvidence>(checkpoint.lattice_origin, checkpoint.extent);
    auto& state = *candidate->state_;
    RasterBatch batch;
    batch.anchor_poses = loaded.anchors;
    // Reuse uniqueness validation for lookup, borrowing immutable checkpoint rays.
    std::map<std::string, const InferredRay*> rays_by_id;
    for (const auto& ray : checkpoint.inferred_rays) {
        std::vector<Cell> cells;
        if (ray.id.empty() || !rays_by_id.emplace(ray.id, &ray).second || !loaded.anchors.count(ray.anchor_id)
            || detail::evidence_cells(ray.ray, resolution, cells) != FrameStatus::applied
            || std::hypot(ray.ray.endpoint.x - ray.ray.origin.x, ray.ray.endpoint.y - ray.ray.origin.y) > 5.0 + 1e-10) {
            throw std::invalid_argument("invalid checkpoint inferred source");
        }
    }
    batch.inferred_rays = checkpoint.inferred_rays;
    for (const auto& [id, support] : checkpoint.supports) {
        validate_support(id, support, checkpoint);
        batch.supports.push_back({id, support.member});
    }
    for (const auto& tile : checkpoint.free_tiles) {
        if (tile.layer == FreeLayer::inferred) {
            const auto found = rays_by_id.find(tile.source);
            if (found == rays_by_id.end() || found->second->anchor_id != tile.anchor_id) {
                throw std::invalid_argument("missing checkpoint inferred source");
            }
            const auto* ray = found->second;
            std::vector<Cell> cells;
            detail::evidence_cells(ray->ray, resolution, cells);
            const auto allowed = observed_masks(cells);
            const auto mask = allowed.find(tile.tile_index);
            for (std::size_t i = 0; i < tile.mask.size(); ++i) {
                if (tile.mask[i] & static_cast<std::uint8_t>(~(mask == allowed.end() ? 0 : mask->second[i]))) {
                    throw std::invalid_argument("inferred mask exceeds its ray");
                }
            }
        }
        batch.free_tiles.push_back({tile.anchor_id, tile.tile_index, tile.mask, tile.layer, tile.source});
    }
    if (!state.raster.commit(batch)) {
        throw std::logic_error("new checkpoint owner rejected its initial batch");
    }
    auto tiles = checkpoint.free_tiles;
    // 按锚点及瓦片身份排序以便与存档逐项比对。
    std::sort(tiles.begin(), tiles.end(), [](const auto& a, const auto& b) {
        if (a.anchor_id != b.anchor_id) return a.anchor_id < b.anchor_id;
        if (a.layer != b.layer) return a.layer < b.layer;
        if (a.source != b.source) return a.source < b.source;
        return CellOrder{}(a.tile_index, b.tile_index);
    });
    const auto& grid = *state.raster.current().grid;
    if (!(grid.extent == checkpoint.extent) || checksum(grid) != checkpoint.raster_checksum
        || !same_tiles(tiles, state.raster.classified_free_tiles())) {
        throw std::invalid_argument("checkpoint raster or active mask does not match its members");
    }
    state.graph = loaded;
    state.evidence_revision = checkpoint.evidence_revision;
    state.persistent_revision = checkpoint.evidence_revision;
    state.support_identity = checkpoint.support_high_water;
    state.supports = checkpoint.supports;
    return candidate;
}

// 核对版本和锚点完整性后更新投影，参考变化时重置临时观测。
bool StableEvidence::apply_graph(std::uint64_t expected_revision, const StableGraphCut& graph) {
    auto& state = *state_;
    if (expected_revision != revision() || (state.graph && graph.sequence <= state.graph->sequence)) {
        return false;
    }
    // 检查新图是否仍包含已有锚点。
    if (state.graph && !std::all_of(state.graph->anchors.begin(), state.graph->anchors.end(), [&](const auto& anchor) {
            return graph.anchors.find(anchor.first) != graph.anchors.end();
        })) {
        throw std::invalid_argument("graph cut omits an installed anchor");
    }
    auto next = graph;
    const bool reset = state.graph && state.graph->reference_generation != graph.reference_generation;
    FreeEvidence empty;
    RasterBatch batch;
    batch.expected_revision = state.raster.current().revision;
    batch.anchor_poses = graph.anchors;
    batch.minimum_extent = graph.minimum_extent;
    if (!state.raster.commit(batch)) {
        return false;
    }
    state.graph.emplace(std::move(next));
    if (reset) {
        state.tracker.reset();
        state.free = std::move(empty);
    }
    return true;
}

// 验证帧与图的对应关系，暂存几何支撑和空闲变化，提交成功后更新跟踪状态。
StableFrameResult StableEvidence::consume(std::uint64_t expected_revision, const StableBasis& basis,
                                          const GeometryScan& scan, const GeometryProfile* profile,
                                          std::uint64_t now, bool check_historical_deadline) {
    static_assert(std::is_nothrow_move_assignable_v<FreeEvidence>);
    auto& state = *state_;
    if (expected_revision != revision() || !state.graph || basis.graph_sequence != state.graph->sequence
        || state.graph->anchors.find(basis.anchor_id) == state.graph->anchors.end()) {
        return {StableFrameStatus::stale_cut, GeometryStatus::non_independent, false};
    }
    if (state.last_stamp && scan.key.ros_stamp_ns <= *state.last_stamp) {
        return {StableFrameStatus::duplicate, GeometryStatus::non_independent, false};
    }
    if (state.evidence_revision == std::numeric_limits<std::uint64_t>::max()) {
        throw std::overflow_error("stable evidence revision exhausted");
    }
    const auto next_revision = state.evidence_revision + 1;
    auto next_id = state.support_identity;
    auto tracker = state.tracker;
    auto free = state.free;
    const auto geometry = tracker.update(scan, profile, now, check_historical_deadline);
    const auto& graph = *state.graph;
    const auto pose = graph.anchors.at(basis.anchor_id);
    const Transform map(pose);
    const Transform align(alignment(basis.odom_basis, pose));
    const auto& grid = *state.raster.current().grid;
    const FixedProjection cut_projection(resolution, grid.origin);
    RasterBatch batch;
    batch.expected_revision = state.raster.current().revision;
    const auto frame = prepare_rays(scan, basis, graph, map, align, state.projection, batch);
    // 从当前网格读取待更新局部格的初始置信度。
    const auto qualified = free.update(frame, [&](const AnchorScope&, Cell cell) {
        return initial_belief(cell, grid, map);
    });
    if (qualified.status != FrameStatus::applied) {
        return {StableFrameStatus::capacity, geometry.status, false};
    }
    auto plan = prepare_supports(geometry, profile, basis, graph, map, align, state.raster,
                                 state.projection, state.supports, next_revision, next_id);
    try {
        const auto free_world = prepare_free_tiles(observed_masks(qualified.measured), basis, graph,
            state.raster, cut_projection, !state.supports.empty(), batch);
        // 为推断来源的字符串分量加长度前缀防止拼接歧义。
        const auto field = [](const std::string& value) { return std::to_string(value.size()) + ":" + value; };
        const auto& source = scan.key.source;
        const auto inferred_prefix = field(basis.anchor_id) + field(source.backend_boot) + field(source.bridge_boot_id)
            + std::to_string(source.capture_generation) + ":" + std::to_string(source.clock_generation)
            + ":" + field(scan.geometry_id);
        const auto inferred_suffix = field(scan.key.source_epoch) + field(scan.key.raw_gid) + field(scan.key.bridge_gid);
        for (const auto& observation : qualified.inferred) {
            std::string id;
            id.reserve(inferred_prefix.size() + observation.ray_id.size() + 21 + inferred_suffix.size());
            id += inferred_prefix;
            id += observation.ray_id;
            id += ':';
            id += std::to_string(observation.path_digest);
            id += inferred_suffix;
            bool changed = false;
            for (const auto& [index, mask] : observed_masks(observation.cells)) {
                const auto prior = state.raster.free_mask(basis.anchor_id, index, FreeLayer::inferred, id);
                auto replacement = prior.value_or(FreeMask{});
                for (std::size_t i = 0; i < mask.size(); ++i) replacement[i] |= mask[i];
                if (prior && replacement == *prior) continue;
                batch.free_tiles.push_back({basis.anchor_id, index, replacement, FreeLayer::inferred, id});
                changed = true;
            }
            if (changed) batch.inferred_rays.push_back({id, basis.anchor_id, observation.ray});
        }
        remove_covered_supports(free_world, state.supports, graph, cut_projection, next_revision, plan);
        prepare_bindings(plan, tracker, geometry);
        for (const auto& [id, support] : plan.replacements) {
            batch.supports.push_back({id, support.member});
        }
        for (const auto& id : plan.removals) {
            batch.supports.push_back({id, std::nullopt});
        }
        if (!state.raster.commit_live(batch)) {
            return {StableFrameStatus::stale_cut, geometry.status, plan.unresolved};
        }
    } catch (const std::length_error&) {
        return {StableFrameStatus::capacity, geometry.status, plan.unresolved};
    }
    const bool persistent_change = state.raster.current().content_changed
        || !plan.replacements.empty() || !plan.removals.empty() || next_id != state.support_identity;
    for (const auto& id : plan.removals) {
        state.supports.erase(id);
    }
    for (const auto& entry : plan.replacements) {
        state.supports.erase(entry.first);
    }
    state.supports.merge(plan.replacements);
    state.tracker.swap(tracker);
    state.free = std::move(free);
    state.evidence_revision = next_revision;
    if (persistent_change) {
        state.persistent_revision = next_revision;
    }
    state.support_identity = next_id;
    state.last_stamp = scan.key.ros_stamp_ns;
    return {StableFrameStatus::applied, geometry.status, plan.unresolved};
}

// 已装载图时读取栅格修订，否则返回初始版本。
std::uint64_t StableEvidence::revision() const noexcept {
    return state_->graph ? state_->raster.current().revision - 1 : 0;
}

// 读取最近应用的证据修订号。
std::uint64_t StableEvidence::evidence_revision() const noexcept { return state_->evidence_revision; }
// 读取最后改变持久内容的修订号。
std::uint64_t StableEvidence::persistent_revision() const noexcept { return state_->persistent_revision; }
// 借用当前栅格提交结果。
const RasterCommit& StableEvidence::raster() const noexcept { return state_->raster.current(); }
// 提供按编号组织的稳定支撑只读表。
const Supports& StableEvidence::supports() const noexcept { return state_->supports; }
// 从栅格汇总当前空闲瓦片。
std::vector<RasterFreeTile> StableEvidence::free_tiles() const { return state_->raster.free_tiles(); }
// 列出跟踪器仍保留绑定的支撑编号。
std::vector<std::string> StableEvidence::bound_support_ids() const { return state_->tracker.bound_support_ids(); }

}  // namespace minimal_vehicle::native
