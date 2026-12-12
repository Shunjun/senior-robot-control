#include "fixed_raster.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <variant>

namespace minimal_vehicle::native {
namespace {

constexpr std::uint64_t max_grid_side = 65'536;
constexpr std::uint64_t max_grid_cells = 1'048'576;
constexpr auto unknown = static_cast<std::uint8_t>(OccupancyValue::unknown);

struct CellOrder {
    // 按横纵索引稳定排序单元。
    bool operator()(Cell left, Cell right) const noexcept {
        return left.x < right.x || (left.x == right.x && left.y < right.y);
    }
};

struct MemberKey {
    std::string id;  // Support ID, or anchor ID for a free tile.
    std::optional<Cell> tile;
    FreeLayer layer = FreeLayer::legacy;
    std::string source{};

    // 按成员身份字段排序以区分不同支撑和空闲来源。
    friend bool operator<(const MemberKey& left, const MemberKey& right) noexcept {
        if (left.tile.has_value() != right.tile.has_value()) {
            return !left.tile;
        }
        if (left.id != right.id) {
            return left.id < right.id;
        }
        if (left.layer != right.layer) return left.layer < right.layer;
        if (left.source != right.source) return left.source < right.source;
        return left.tile && CellOrder{}(*left.tile, *right.tile);
    }
};

struct Anchor {
    AnchorPose2D pose;
    std::set<MemberKey> members;
};

struct Record {
    std::string anchor;
    std::variant<SupportGeometry, FreeTileGeometry> geometry;
    std::vector<Cell> occupied;
    FreeTileProjection free;
    // Bit reverse entries share this immutable key across record versions.
    // Its lifetime spans both resident and staged indices during publication.
    std::shared_ptr<const MemberKey> identity{};
};

struct Contributors {
    std::set<std::string> support_ids;
    std::size_t free = 0;
    std::size_t measured = 0;
    std::size_t inferred = 0;

    // 判断该格是否已无支撑及空闲贡献。
    bool empty() const noexcept { return support_ids.empty() && !free; }
    // 按支撑优先规则将贡献归约为占据像素。
    std::uint8_t pixel() const noexcept {
        return static_cast<std::uint8_t>(raster_value(!support_ids.empty(), free != 0));
    }
};

using Members = std::map<MemberKey, std::unique_ptr<Record>>;
using Anchors = std::map<std::string, Anchor>;
using Reverse = std::map<Cell, Contributors, CellOrder>;
// Only occupied cells enter this index. Ordered columns and rows let a query
// skip both empty space and free-only records within its half-open bounds.
using OccupiedColumns = std::map<std::int64_t, std::set<std::int64_t>>;
using Bit = std::pair<std::shared_ptr<const MemberKey>, std::size_t>;
struct BitOrder {
    // 先比较共享成员的所有权，再区分成员内的位。
    bool operator()(const Bit& left, const Bit& right) const noexcept {
        const std::owner_less<std::shared_ptr<const MemberKey>> order;
        if (order(left.first, right.first)) return true;
        if (order(right.first, left.first)) return false;
        return left.second < right.second;
    }
};
using BitReverse = std::map<Cell, std::set<Bit, BitOrder>, CellOrder>;

// 拒绝空区间并计算无符号轴跨度。
std::uint64_t axis_size(std::int64_t lower, std::int64_t upper) {
    if (lower >= upper) {
        throw std::length_error("coverage_limit: fixed extent");
    }
    return static_cast<std::uint64_t>(upper) - static_cast<std::uint64_t>(lower);
}

// 校验网格宽高和总覆盖规模。
void check_extent(RasterExtent bounds) {
    const auto width = axis_size(bounds.lower.x, bounds.upper.x);
    const auto height = axis_size(bounds.lower.y, bounds.upper.y);
    if (width > max_grid_side || height > max_grid_side || width > max_grid_cells / height) {
        throw std::length_error("coverage_limit: fixed extent");
    }
}

// 逐轴合并边界得到覆盖两者的范围。
void extend(RasterExtent& bounds, RasterExtent extra) {
    bounds.lower = {std::min(bounds.lower.x, extra.lower.x), std::min(bounds.lower.y, extra.lower.y)};
    bounds.upper = {std::max(bounds.upper.x, extra.upper.x), std::max(bounds.upper.y, extra.upper.y)};
}

// 由横向上下界之差取得行宽。
std::size_t width(RasterExtent bounds) {
    return static_cast<std::size_t>(bounds.upper.x - bounds.lower.x);
}

// 把相对范围起点的行列换算成一维像素偏移。
std::size_t offset(RasterExtent extent, Cell cell) {
    return static_cast<std::size_t>(cell.y - extent.lower.y) * width(extent)
        + static_cast<std::size_t>(cell.x - extent.lower.x);
}

// 对负坐标也按向下取整计算瓦片编号。
std::int64_t tile_axis(std::int64_t cell) {
    return cell / free_tile_side - (cell % free_tile_side < 0);
}

// 将局部格相对瓦片起点的位置换算为位序号。
std::size_t local_bit(Cell tile, Cell local) {
    const auto x = local.x - tile.x * free_tile_side;
    const auto y = local.y - tile.y * free_tile_side;
    return static_cast<std::size_t>(y * free_tile_side + x);
}

// 检查整块空闲掩码是否没有置位。
bool empty(const FreeMask& mask) {
    // 判断单个掩码字节是否全零。
    return std::all_of(mask.begin(), mask.end(), [](auto byte) { return byte == 0; });
}

// 精确比较两锚点的平移与旋转。
bool same_pose(AnchorPose2D left, AnchorPose2D right) {
    return left.translation.x == right.translation.x && left.translation.y == right.translation.y
        && left.yaw == right.yaw;
}

// 从现有索引移除被修改项并合入非空暂存结果。
template<class Map, class IsEmpty>
void publish(Map& resident, Map& staged, IsEmpty is_empty) {
    // All allocating work has finished. Both maps use the same allocator;
    // erasure and node transfer leave unrelated entries in place.
    for (auto entry = staged.begin(); entry != staged.end();) {
        resident.erase(entry->first);
        if (is_empty(entry->second)) {
            entry = staged.erase(entry);
        } else {
            ++entry;
        }
    }
    resident.merge(staged);
}

// 首次编辑时从原索引复制值，后续修改共用暂存项。
template<class Map>
auto& stage_value(Map& stage, const Map& resident, const typename Map::key_type& key) {
    auto [entry, inserted] = stage.try_emplace(key);
    if (inserted) {
        if (const auto old = resident.find(key); old != resident.end()) {
            entry->second = old->second;
        }
    }
    return entry->second;
}

}  // namespace

struct FixedRaster::State {
    // 创建固定投影并核实初始覆盖范围。
    State(double size, Point origin, RasterExtent bounds, Mode evidence_mode)
        : projection(size, origin), resolution(size), lattice_origin(origin), initial_extent(bounds), mode(evidence_mode) {
        check_extent(bounds);
    }

    // 按成员几何类型更新占用投影或空闲覆盖关系。
    void project(Record& record, AnchorPose2D pose) const {
        if (const auto* support = std::get_if<SupportGeometry>(&record.geometry)) {
            record.occupied = projection.support_projection(*support, pose);
        } else {
            record.free = projection.free_projection(std::get<FreeTileGeometry>(record.geometry), pose);
        }
    }

    // 优先使用本批更新的锚点位姿，找不到已知锚点时报错。
    AnchorPose2D pose_for(const Anchors& poses, const std::string& anchor) const {
        const auto updated = poses.find(anchor);
        if (updated != poses.end()) {
            return updated->second.pose;
        }
        if (const auto existing = anchors.find(anchor); existing != anchors.end()) {
            return existing->second.pose;
        }
        throw std::invalid_argument("unknown raster anchor");
    }

    // 重投影移动锚点关联的成员，再合并显式支撑和瓦片变更。
    Members stage_members(const RasterBatch& batch, Anchors& poses) const {
        Members edits;
        for (const auto& [anchor, pose] : batch.anchor_poses) {
            if (anchor.empty() || !std::isfinite(pose.translation.x)
                || !std::isfinite(pose.translation.y) || !std::isfinite(pose.yaw)) {
                throw std::invalid_argument("invalid raster anchor pose");
            }
            const auto old = anchors.find(anchor);
            if (old != anchors.end() && same_pose(old->second.pose, pose)) {
                continue;
            }
            auto& staged = stage_value(poses, anchors, anchor);
            staged.pose = pose;
            for (const auto& key : staged.members) {
                const auto& record = *members.at(key);
                edits.emplace(key, std::make_unique<Record>(
                    Record{record.anchor, record.geometry, {}, {}}));
            }
        }
        std::set<MemberKey> explicit_keys;
        // 拒绝空标识或同批重复编辑的成员键。
        const auto check_key = [&](const MemberKey& key) {
            if (key.id.empty() || !explicit_keys.insert(key).second) {
                throw std::invalid_argument("empty or repeated raster member");
            }
        };
        for (const auto& edit : batch.supports) {
            const MemberKey key{edit.id, std::nullopt};
            check_key(key);
            if (!edit.replacement) {
                edits[key].reset();
                continue;
            }
            const auto& support = *edit.replacement;
            if (support.geometry.resolution_m != resolution || support.geometry.local_cells.empty()) {
                throw std::invalid_argument("support must have cells on the fixed resolution");
            }
            edits[key] = std::make_unique<Record>(
                Record{support.anchor_id, support.geometry, {}, {}});
        }
        for (const auto& edit : batch.free_tiles) {
            const MemberKey key{edit.anchor_id, edit.tile_index, edit.layer, edit.source};
            check_key(key);
            if (edit.layer > FreeLayer::inferred
                || (mode == Mode::cells ? !edit.source.empty()
                    : (edit.layer == FreeLayer::inferred) != !edit.source.empty())) {
                throw std::invalid_argument("invalid free contribution source");
            }
            if (!edit.replacement || empty(*edit.replacement)) {
                edits[key].reset();
                continue;
            }
            const auto old = members.find(key);
            if (old != members.end()
                && std::get<FreeTileGeometry>(old->second->geometry).active_mask == *edit.replacement) {
                continue;  // The graph correction, if any, already staged this tile.
            }
            FreeTileGeometry tile{resolution, edit.tile_index, *edit.replacement};
            edits[key] = std::make_unique<Record>(Record{edit.anchor_id, tile, {}, {}});
        }
        for (auto& [key, record] : edits) {
            if (record) {
                project(*record, pose_for(poses, record->anchor));
            }
        }
        return edits;
    }

    // 从旧贡献扣除删除项并加入新投影，生成反向索引增量。
    Reverse stage_reverse(const Members& edits, bool include_free = true) const {
        Reverse changed;
        // 按新增或移除方向调整贡献计数。
        const auto change_count = [](std::size_t& count, bool add) {
            if (add) {
                ++count;
            } else {
                --count;
            }
        };
        // 逐格更新支撑编号集合和各空闲层计数。
        const auto adjust = [&](const MemberKey& key, const Record& value, bool add) {
            for (const auto cell : value.occupied) {
                auto& ids = stage_value(changed, reverse, cell).support_ids;
                if (add) {
                    ids.insert(key.id);
                } else {
                    ids.erase(key.id);
                }
            }
            if (include_free) {
                for (const auto cell : value.free.free) {
                    auto& counts = stage_value(changed, reverse, cell);
                    change_count(counts.free, add);
                    if (key.layer == FreeLayer::measured) change_count(counts.measured, add);
                    if (key.layer == FreeLayer::inferred) change_count(counts.inferred, add);
                }
            }
        };
        for (const auto& [key, value] : edits) {
            if (const auto old = members.find(key); old != members.end()) {
                adjust(key, *old->second, false);
            }
            if (value) {
                adjust(key, *value, true);
            }
        }
        return changed;
    }

    // 结合新旧占用及重叠索引撤销冲突空闲位，重投影受影响成员。
    void invalidate_free(Members& edits, const Anchors& poses, const std::vector<Cell>& hits) const {
        // This lookup asks only whether supports occupy a cell. Free-only
        // changes cannot affect that answer; count them once at final staging.
        const auto staged = stage_reverse(edits, false);
        std::set<Cell, CellOrder> occupied(hits.begin(), hits.end());
        for (const auto& [key, record] : edits) {
            if (!record) {
                continue;
            }
            occupied.insert(record->occupied.begin(), record->occupied.end());
            for (const auto& overlap : record->free.overlaps) {
                const auto cell = overlap.target_cell;
                const auto& index = staged.find(cell) != staged.end() ? staged : reverse;
                const auto contribution = index.find(cell);
                if (contribution != index.end() && !contribution->second.support_ids.empty()) {
                    occupied.insert(cell);
                }
            }
        }
        std::map<MemberKey, std::set<std::size_t>> clear;
        for (const auto cell : occupied) {
            if (const auto prior = bit_reverse.find(cell); prior != bit_reverse.end()) {
                for (const auto& [identity, bit] : prior->second) {
                    const auto& key = *identity;
                    if (mode == Mode::cells && key.layer != FreeLayer::inferred) continue;
                    if (edits.find(key) == edits.end()) {
                        clear[key].insert(bit);
                    }
                }
            }
        }
        for (const auto& [key, record] : edits) {
            if (record && key.tile && (mode != Mode::cells || key.layer == FreeLayer::inferred)) {
                for (const auto& [target, local] : record->free.overlaps) {
                    if (occupied.find(target) != occupied.end()) {
                        clear[key].insert(local_bit(*key.tile, local));
                    }
                }
            }
        }
        for (const auto& [key, bits] : clear) {
            auto& record = edits[key];
            const auto prior = members.find(key);
            if (!record) {
                const auto& previous = *members.at(key);
                record = std::make_unique<Record>(
                    Record{previous.anchor, previous.geometry, {}, {}});
            }
            auto& mask = std::get<FreeTileGeometry>(record->geometry).active_mask;
            for (const auto bit : bits) {
                mask[bit / 8] &= static_cast<std::uint8_t>(~(1u << (bit % 8)));
            }
            if (empty(mask)) {
                if (prior == members.end()) {
                    edits.erase(key);
                } else {
                    record.reset();
                }
            } else {
                project(*record, pose_for(poses, record->anchor));
            }
        }
    }

    // 暂存世界格到局部空闲位的反向映射变化。
    BitReverse stage_bits(const Members& edits) const {
        BitReverse changed;
        // 按重叠关系添加或移除成员的局部位索引。
        const auto adjust = [&](const MemberKey& key, const Record& record, bool add) {
            for (const auto& [target, local] : record.free.overlaps) {
                auto& bits = stage_value(changed, bit_reverse, target);
                Bit bit{record.identity, local_bit(*key.tile, local)};
                if (add) {
                    bits.insert(std::move(bit));
                } else {
                    bits.erase(bit);
                }
            }
        };
        for (const auto& [key, record] : edits) {
            if (!key.tile) {
                continue;
            }
            if (const auto old = members.find(key); old != members.end()) {
                adjust(key, *old->second, false);
            }
            if (record) {
                const auto old = members.find(key);
                record->identity = old == members.end() ? std::make_shared<const MemberKey>(key)
                                                       : old->second->identity;
                adjust(key, *record, true);
            }
        }
        return changed;
    }

    // 定位受影响目标格并清除相交的推断空闲位。
    void revoke_cell_inferred(Members& edits, const Anchors& poses, const std::vector<Cell>& cells) const {
        std::set<Cell, CellOrder> targets(cells.begin(), cells.end());
        std::map<MemberKey, std::set<std::size_t>> cleared;
        for (const auto cell : targets) {
            if (const auto old = bit_reverse.find(cell); old != bit_reverse.end()) {
                for (const auto& [key, bit] : old->second)
                    if (key->layer == FreeLayer::inferred && edits.find(*key) == edits.end())
                        cleared[*key].insert(bit);
            }
        }
        for (const auto& [key, record] : edits) {
            if (record && key.tile && key.layer == FreeLayer::inferred) {
                for (const auto& [world, local] : record->free.overlaps)
                    if (targets.count(world)) cleared[key].insert(local_bit(*key.tile, local));
            }
        }
        for (const auto& [key, bits] : cleared) {
            auto& record = edits[key];
            if (!record) {
                const auto& old = *members.at(key);
                record = std::make_unique<Record>(Record{old.anchor, old.geometry, {}, {}});
            }
            auto& mask = std::get<FreeTileGeometry>(record->geometry).active_mask;
            for (const auto bit : bits) mask[bit / 8] &= static_cast<std::uint8_t>(~(1u << (bit % 8)));
            if (empty(mask)) {
                if (members.count(key)) record.reset();
                else edits.erase(key);
            } else project(*record, pose_for(poses, record->anchor));
        }
    }

    // 用世界命中射线检查推断路径遮挡，更新受影响的成员掩码。
    void revoke_inferred(Members& edits, const Anchors& poses, const RasterBatch& batch) const {
        if (batch.world_hits.empty()) return;
        // Broad phase only: cells along the ray plus their neighbours cover
        // the existing corridor tolerance. Exact occlusion_distance remains
        // the authority; unusable coordinates fall back to the full hit list.
        constexpr double spacing = free_cell_size_m * (free_tile_side / 4);
        struct HitIndex {
            std::vector<RaySegment> rays;
            std::map<Cell, std::vector<std::size_t>, CellOrder> buckets;
            std::vector<std::size_t> seen;
            std::size_t generation = 0;
            double scale = 1;
            bool usable = true;
        };
        std::map<std::string, HitIndex> local_hits;
        for (const auto& [id, ray] : inferred) {
            auto [hits, added] = local_hits.try_emplace(ray.anchor_id);
            auto& index = hits->second;
            if (added) {
                const auto pose = pose_for(poses, ray.anchor_id);
                const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
                // 把世界射线端点转换到锚点局部坐标。
                const auto inverse = [&](Point point) {
                    const auto x = point.x - pose.translation.x, y = point.y - pose.translation.y;
                    return Point{c * x + s * y, -s * x + c * y};
                };
                for (const auto& hit : batch.world_hits) {
                    const RaySegment local{inverse(hit.origin), inverse(hit.endpoint)};
                    index.scale = std::max({index.scale, std::abs(local.origin.x), std::abs(local.origin.y)});
                    const double x = std::floor(local.endpoint.x / spacing), y = std::floor(local.endpoint.y / spacing);
                    if (!(std::abs(x) < 0x1p52 && std::abs(y) < 0x1p52)) index.usable = false;
                    else index.buckets[{static_cast<std::int64_t>(x), static_cast<std::int64_t>(y)}].push_back(index.rays.size());
                    index.rays.push_back(local);
                }
                index.seen.resize(index.rays.size());
            }
            std::optional<double> stop;
            const auto& geometry = ray.ray;
            // 比较同一路径上的遮挡距离，保留最近截断位置。
            const auto compare = [&](const RaySegment& hit) {
                const auto distance = detail::occlusion_distance(geometry, hit);
                if (distance && (!stop || *distance < *stop)) stop = distance;
            };
            const auto length = std::hypot(ray.ray.endpoint.x - ray.ray.origin.x, ray.ray.endpoint.y - ray.ray.origin.y);
            const auto roundoff = 64 * std::numeric_limits<double>::epsilon()
                * std::max({index.scale, length, std::abs(ray.ray.origin.x), std::abs(ray.ray.origin.y)});
            std::vector<Cell> cells;
            if (!index.usable || free_cell_size_m / 2 + 2 * roundoff >= spacing
                || detail::evidence_cells(ray.ray, spacing, cells) != FrameStatus::applied) {
                for (const auto& hit : index.rays) compare(hit);
            } else {
                ++index.generation;
                for (const auto cell : cells) {
                    for (auto x = cell.x - 1; x <= cell.x + 1; ++x) {
                        for (auto y = cell.y - 1; y <= cell.y + 1; ++y) {
                            const auto bucket = index.buckets.find({x, y});
                            if (bucket == index.buckets.end()) continue;
                            for (const auto candidate : bucket->second) {
                                if (index.seen[candidate] == index.generation) continue;
                                index.seen[candidate] = index.generation;
                                compare(index.rays[candidate]);
                            }
                        }
                    }
                }
            }
            if (!stop) continue;
            const auto dx = ray.ray.endpoint.x - ray.ray.origin.x;
            const auto dy = ray.ray.endpoint.y - ray.ray.origin.y;
            // Visit only this source's tiles, not every persistent free tile.
            const auto& keys = inferred_members.at(id);
            for (const auto& key : keys) {
                const auto entry = edits.find(key);
                if (entry != edits.end() && !entry->second) continue;
                const auto& old = entry == edits.end() ? *members.at(key) : *entry->second;
                const auto& prior = std::get<FreeTileGeometry>(old.geometry).active_mask;
                auto mask = prior;
                for (std::size_t bit = 0; bit < mask.size() * 8; ++bit) {
                    if (!(mask[bit / 8] & (1u << (bit % 8)))) continue;
                    const double x = (key.tile->x * free_tile_side + static_cast<std::int64_t>(bit % free_tile_side) + .5) * resolution;
                    const double y = (key.tile->y * free_tile_side + static_cast<std::int64_t>(bit / free_tile_side) + .5) * resolution;
                    if (((x - ray.ray.origin.x) * dx + (y - ray.ray.origin.y) * dy) / length >= *stop) {
                        mask[bit / 8] &= static_cast<std::uint8_t>(~(1u << (bit % 8)));
                    }
                }
                if (mask == prior) continue;
                if (empty(mask)) edits[key].reset();
                else {
                    auto record = std::make_unique<Record>(Record{old.anchor, old.geometry, {}, {}});
                    std::get<FreeTileGeometry>(record->geometry).active_mask = mask;
                    project(*record, pose_for(poses, ray.anchor_id));
                    edits[key] = std::move(record);
                }
            }
        }
    }

    // 按变化单元更新各列中仍有支撑的行号。
    OccupiedColumns stage_occupied(const Reverse& changed) const {
        OccupiedColumns columns;
        for (const auto& [cell, contributors] : changed) {
            const auto prior = reverse.find(cell);
            const bool was_occupied = prior != reverse.end() && !prior->second.support_ids.empty();
            const bool occupied = !contributors.support_ids.empty();
            if (was_occupied == occupied) {
                continue;
            }
            auto& rows = stage_value(columns, occupied_columns, cell.x);
            if (occupied) {
                rows.insert(cell.y);
            } else {
                rows.erase(cell.y);
            }
        }
        return columns;
    }

    // 根据新范围和贡献变化生成下一版网格，尽可能复用已有像素。
    RasterCommit stage_grid(const Reverse& changed, const RasterBatch& batch) const {
        const auto old = current.grid;
        auto extent = old ? old->extent : initial_extent;
        if (batch.minimum_extent) {
            check_extent(*batch.minimum_extent);
            extend(extent, *batch.minimum_extent);
        }
        for (const auto& [cell, contributors] : changed) {
            if (!contributors.empty()) {
                extend(extent, {cell, {cell.x + 1, cell.y + 1}});
            }
        }
        check_extent(extent);
        std::set<Cell, CellOrder> dirty;
        std::vector<std::pair<Cell, std::uint8_t>> pixels;
        const bool expanded = !old || !(old->extent == extent);
        for (const auto& [cell, contributors] : changed) {
            dirty.insert({tile_axis(cell.x), tile_axis(cell.y)});
            const auto pixel = contributors.pixel();
            if (expanded || old->pixels[offset(extent, cell)] != pixel) {
                pixels.emplace_back(cell, pixel);
            }
        }
        RasterCommit next{current.revision + 1, old, {dirty.begin(), dirty.end()}};
        if (expanded || !pixels.empty()) {
            auto grid = std::make_shared<FixedGrid>();
            grid->extent = extent;
            grid->origin = {lattice_origin.x + static_cast<double>(extent.lower.x) * resolution,
                            lattice_origin.y + static_cast<double>(extent.lower.y) * resolution};
            if (!std::isfinite(grid->origin.x) || !std::isfinite(grid->origin.y)) {
                throw std::out_of_range("raster extent origin is not finite");
            }
            grid->version = old ? old->version + 1 : 1;
            if (expanded) {
                grid->pixels.assign(width(extent) * static_cast<std::size_t>(extent.upper.y - extent.lower.y),
                                    unknown);
                if (old) {
                    for (auto y = old->extent.lower.y; y < old->extent.upper.y; ++y) {
                        const Cell row{old->extent.lower.x, y};
                        std::copy_n(old->pixels.begin() + offset(old->extent, row), width(old->extent),
                                    grid->pixels.begin() + offset(extent, row));
                    }
                }
            } else {
                grid->pixels = old->pixels;
            }
            for (const auto& [cell, value] : pixels) {
                grid->pixels[offset(extent, cell)] = value;
            }
            next.grid = std::move(grid);
        }
        return next;
    }

    FixedProjection projection;
    double resolution;
    Point lattice_origin;
    RasterExtent initial_extent;
    Mode mode;
    RasterCommit current;
    Members members;
    Anchors anchors;
    Reverse reverse;
    OccupiedColumns occupied_columns;
    BitReverse bit_reverse;
    std::map<std::string, InferredRay> inferred;
    std::map<std::string, std::set<MemberKey>> inferred_members;
};

// 为给定模式、原点和范围分配栅格内部状态。
FixedRaster::FixedRaster(double resolution, Point lattice_origin, RasterExtent initial_extent, Mode mode)
    : state_(std::make_unique<State>(resolution, lattice_origin, initial_extent, mode)) {}

// 释放成员、反向索引和网格状态。
FixedRaster::~FixedRaster() = default;

// 按完整批次约束提交栅格变更。
bool FixedRaster::commit(const RasterBatch& batch) {
    return commit_impl(batch, false);
}

// 实时提交时允许推迟超出容量的新推断来源。
bool FixedRaster::commit_live(const RasterBatch& batch) {
    return commit_impl(batch, true);
}

// 核对版本后暂存投影、撤销和索引变更，构建新网格成功后统一发布。
bool FixedRaster::commit_impl(const RasterBatch& batch, bool defer_new_inferred) {
    auto& state = *state_;
    if (batch.expected_revision != state.current.revision) {
        return false;
    }
    if (state.current.revision == std::numeric_limits<std::uint64_t>::max()) {
        throw std::overflow_error("raster cut revision exhausted");
    }
    Anchors poses;
    auto edits = state.stage_members(batch, poses);
    if (state.mode == Mode::cells) {
        if (!batch.inferred_rays.empty()) throw std::invalid_argument("cell evidence cannot retain ray sources");
        state.revoke_cell_inferred(edits, poses, batch.inferred_invalidations);
    }
    state.revoke_inferred(edits, poses, batch);
    state.invalidate_free(edits, poses, batch.transient_hits);
    std::map<std::string, InferredRay> inferred;
    std::map<std::string, std::set<MemberKey>> inferred_members;
    for (const auto& ray : batch.inferred_rays) {
        if (ray.id.empty() || (!state.anchors.count(ray.anchor_id) && !poses.count(ray.anchor_id))) {
            throw std::invalid_argument("invalid inferred anchor or identity");
        }
        const auto prior = state.inferred.find(ray.id);
        if (prior == state.inferred.end()) inferred.emplace(ray.id, ray);
        else {
            std::vector<Cell> old_path, new_path;
            detail::evidence_cells(prior->second.ray, state.resolution, old_path);
            detail::evidence_cells(ray.ray, state.resolution, new_path);
            if (prior->second.anchor_id != ray.anchor_id || old_path != new_path) {
                throw std::invalid_argument("inferred source identity collision");
            }
        }
        stage_value(inferred_members, state.inferred_members, ray.id);
    }
    std::vector<std::string> retired;
    for (const auto& [key, record] : edits) {
        if (key.layer == FreeLayer::inferred && state.mode == Mode::legacy_rays) {
            if (!state.inferred.count(key.source) && !inferred.count(key.source)) {
                throw std::invalid_argument("missing inferred ray");
            }
            const auto& ray = inferred.count(key.source) ? inferred.at(key.source) : state.inferred.at(key.source);
            if (ray.anchor_id != key.id) throw std::invalid_argument("inferred tile anchor mismatch");
            auto& keys = stage_value(inferred_members, state.inferred_members, key.source);
            if (record) keys.insert(key);
            else keys.erase(key);
        }
    }
    for (const auto& [id, keys] : inferred_members) if (keys.empty()) retired.push_back(id);
    if (state.inferred.size() + inferred.size() - retired.size() > 100'000) {
        if (!defer_new_inferred) throw std::length_error("inferred source capacity");
        const auto old_retired = static_cast<std::size_t>(std::count_if(retired.begin(), retired.end(),
            // 仅统计当前存在的待退役推断来源。
            [&](const auto& id) { return state.inferred.count(id) != 0; }));
        auto slots = 100'000 - (state.inferred.size() - old_retired);
        // All input records have been validated and mandatory revocations are
        // already staged. Keep existing sources; admit complete new sources in
        // key order, using slots released by this very transaction first.
        for (auto ray = inferred.begin(); ray != inferred.end();) {
            const auto keys = inferred_members.find(ray->first);
            if (keys->second.empty()) {
                ++ray;  // Already retired; contributes nothing to the count.
            } else if (slots) {
                --slots;
                ++ray;
            } else {
                for (const auto& key : keys->second) edits.erase(key);
                inferred_members.erase(keys);
                ray = inferred.erase(ray);
            }
        }
    }
    // Deferred additions never enter owner membership, reverse indices or the
    // new grid. Ordinary frames take this same staging path only once.
    for (const auto& [key, record] : edits) {
        if (const auto old = state.members.find(key); old != state.members.end()) {
            stage_value(poses, state.anchors, old->second->anchor).members.erase(key);
        }
        if (record) {
            stage_value(poses, state.anchors, record->anchor).members.insert(key);
        }
    }
    auto reverse = state.stage_reverse(edits);
    auto next = state.stage_grid(reverse, batch);
    // Staged edits already omit equal free masks and deferred source additions.
    // Inspect only this transaction, never serialize/hash the resident graph.
    next.content_changed = !poses.empty() || !inferred.empty() || !retired.empty()
        || !state.current.grid || !(next.grid->extent == state.current.grid->extent)
        // 判断编辑是否新增有效记录或触及已有成员。
        || std::any_of(edits.begin(), edits.end(), [&](const auto& entry) {
            return entry.second || state.members.count(entry.first);
        });
    auto bits = state.stage_bits(edits);
    auto occupied = state.stage_occupied(reverse);

    // 保留暂存锚点，即使当前没有关联成员。
    publish(state.anchors, poses, [](const Anchor&) { return false; });
    // 过滤表示删除的空成员记录。
    publish(state.members, edits, [](const auto& record) { return !record; });
    // 清除已经没有贡献的反向索引项。
    publish(state.reverse, reverse, [](const auto& counts) { return counts.empty(); });
    // 清除不再关联局部位的目标格。
    publish(state.bit_reverse, bits, [](const auto& indexed) { return indexed.empty(); });
    // 移除没有占用行的列。
    publish(state.occupied_columns, occupied, [](const auto& rows) { return rows.empty(); });
    state.inferred.merge(inferred);
    // 保留此次发布的全部对应关系。
    publish(state.inferred_members, inferred_members, [](const auto&) { return false; });
    for (const auto& id : retired) {
        state.inferred.erase(id);
        state.inferred_members.erase(id);
    }
    state.current = std::move(next);
    return true;
}

// 借用当前已提交的网格及其版本信息。
const RasterCommit& FixedRaster::current() const noexcept {
    return state_->current;
}

// 按锚点、瓦片和来源查找有效掩码，缺失时返回空值。
std::optional<FreeMask> FixedRaster::free_mask(const std::string& anchor_id, Cell tile_index,
                                            FreeLayer layer, const std::string& source) const {
    const auto found = state_->members.find({anchor_id, tile_index, layer, source});
    if (found == state_->members.end()) {
        return std::nullopt;
    }
    return std::get<FreeTileGeometry>(found->second->geometry).active_mask;
}

// 合并同一锚点瓦片的空闲位并导出。
std::vector<RasterFreeTile> FixedRaster::free_tiles() const {
    std::map<MemberKey, FreeMask> masks;
    for (const auto& tile : classified_free_tiles()) {
        auto& mask = masks[{tile.anchor_id, tile.tile_index}];
        for (std::size_t i = 0; i < mask.size(); ++i) mask[i] |= tile.mask[i];
    }
    std::vector<RasterFreeTile> result;
    for (const auto& [key, mask] : masks) result.push_back({key.id, *key.tile, mask});
    return result;
}

// 按层及来源保留各空闲瓦片的独立掩码。
std::vector<RasterFreeTile> FixedRaster::classified_free_tiles() const {
    std::vector<RasterFreeTile> result;
    for (const auto& [key, record] : state_->members) {
        if (key.tile) {
            result.push_back({key.id, *key.tile,
                              std::get<FreeTileGeometry>(record->geometry).active_mask, key.layer, key.source});
        }
    }
    return result;
}

// 复制当前仍有效的推断射线。
std::vector<InferredRay> FixedRaster::inferred_rays() const {
    std::vector<InferredRay> result;
    for (const auto& [id, ray] : state_->inferred) result.push_back(ray);
    return result;
}

// 从反向贡献计数还原实测、推断和稳定支撑状态。
RasterCellEvidence FixedRaster::cell_evidence(Cell cell) const noexcept {
    const auto found = state_->reverse.find(cell);
    if (found == state_->reverse.end()) return {};
    const auto& c = found->second;
    return {c.measured != 0, c.inferred != 0, !c.support_ids.empty()};
}

// 按支撑、实测、推断的优先顺序生成持久像素。
std::vector<std::uint8_t> FixedRaster::classified_pixels() const {
    const auto& grid = *state_->current.grid;
    std::vector<std::uint8_t> result(grid.pixels.size(), 0);
    for (const auto& [cell, c] : state_->reverse)
        result[offset(grid.extent, cell)] = !c.support_ids.empty() ? 4 : c.measured ? 1 : c.inferred ? 2 : 0;
    return result;
}

// 按列索引收集范围内的支撑编号，超过查询预算时返回空值。
std::optional<std::vector<std::string>> FixedRaster::nearby_supports(RasterExtent bounds,
                                                                    std::size_t limit) const {
    axis_size(bounds.lower.x, bounds.upper.x);
    axis_size(bounds.lower.y, bounds.upper.y);
    std::set<std::string> ids;
    for (auto column = state_->occupied_columns.lower_bound(bounds.lower.x);
         column != state_->occupied_columns.end() && column->first < bounds.upper.x; ++column) {
        for (auto row = column->second.lower_bound(bounds.lower.y);
             row != column->second.end() && *row < bounds.upper.y; ++row) {
            const auto& supports = state_->reverse.at({column->first, *row}).support_ids;
            ids.insert(supports.begin(), supports.end());
            if (ids.size() > limit) {
                return std::nullopt;
            }
        }
    }
    return std::vector<std::string>(ids.begin(), ids.end());
}

}  // namespace minimal_vehicle::native
