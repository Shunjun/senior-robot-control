#include "fixed_raster.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <variant>
#include <unordered_set>

namespace minimal_vehicle::native {
namespace {

constexpr std::uint64_t max_grid_side = 65'536;
constexpr std::uint64_t max_grid_cells = 1'048'576;
constexpr auto unknown = static_cast<std::uint8_t>(OccupancyValue::unknown);

struct CellOrder {
    bool operator()(Cell left, Cell right) const noexcept {
        return left.x < right.x || (left.x == right.x && left.y < right.y);
    }
};
struct CellHash {
    std::size_t operator()(Cell cell) const noexcept {
        const auto x = std::hash<std::int64_t>{}(cell.x), y = std::hash<std::int64_t>{}(cell.y);
        return x ^ (y + 0x9e3779b9 + (x << 6) + (x >> 2));
    }
};

template<class T, class Order, class Apply>
void visit_changes(const std::vector<T>& before, const std::vector<T>& after, Order order, Apply apply) {
    // Unchanged contributors need no staged node, erase/reinsert or publication.
    // Keep the generic path valid if a projection ever changes its enumeration.
    if (!std::is_sorted(before.begin(), before.end(), order) || !std::is_sorted(after.begin(), after.end(), order)) {
        for (const auto& value : before) apply(value, false);
        for (const auto& value : after) apply(value, true);
        return;
    }
    auto old = before.begin(), next = after.begin();
    while (old != before.end() || next != after.end()) {
        if (next == after.end() || (old != before.end() && order(*old, *next))) {
            apply(*old++, false);
        } else if (old == before.end() || order(*next, *old)) {
            apply(*next++, true);
        } else {
            ++old;
            ++next;
        }
    }
}

struct MemberKey {
    std::string id;  // Support ID, or anchor ID for a free tile.
    std::optional<Cell> tile;
    FreeLayer layer = FreeLayer::legacy;
    std::string source{};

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

    bool empty() const noexcept { return support_ids.empty() && !free; }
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
    bool operator()(const Bit& left, const Bit& right) const noexcept {
        const std::owner_less<std::shared_ptr<const MemberKey>> order;
        if (order(left.first, right.first)) return true;
        if (order(right.first, left.first)) return false;
        return left.second < right.second;
    }
};
using BitReverse = std::map<Cell, std::set<Bit, BitOrder>, CellOrder>;

std::uint64_t axis_size(std::int64_t lower, std::int64_t upper) {
    if (lower >= upper) {
        throw CoverageLimit{};
    }
    return static_cast<std::uint64_t>(upper) - static_cast<std::uint64_t>(lower);
}

void check_extent(RasterExtent bounds) {
    const auto width = axis_size(bounds.lower.x, bounds.upper.x);
    const auto height = axis_size(bounds.lower.y, bounds.upper.y);
    if (width > max_grid_side || height > max_grid_side || width > max_grid_cells / height) {
        throw CoverageLimit{};
    }
}

void extend(RasterExtent& bounds, RasterExtent extra) {
    bounds.lower = {std::min(bounds.lower.x, extra.lower.x), std::min(bounds.lower.y, extra.lower.y)};
    bounds.upper = {std::max(bounds.upper.x, extra.upper.x), std::max(bounds.upper.y, extra.upper.y)};
}

std::size_t width(RasterExtent bounds) {
    return static_cast<std::size_t>(bounds.upper.x - bounds.lower.x);
}

std::size_t offset(RasterExtent extent, Cell cell) {
    return static_cast<std::size_t>(cell.y - extent.lower.y) * width(extent)
        + static_cast<std::size_t>(cell.x - extent.lower.x);
}

std::int64_t tile_axis(std::int64_t cell) {
    return cell / free_tile_side - (cell % free_tile_side < 0);
}

std::size_t local_bit(Cell tile, Cell local) {
    const auto x = local.x - tile.x * free_tile_side;
    const auto y = local.y - tile.y * free_tile_side;
    return static_cast<std::size_t>(y * free_tile_side + x);
}

bool empty(const FreeMask& mask) {
    return std::all_of(mask.begin(), mask.end(), [](auto byte) { return byte == 0; });
}

// World-space masks include partial overlaps, even under measured or occupied cells.
using WorldMasks = std::map<Cell, FreeMask, CellOrder>;

Cell world_tile(Cell cell) {
    return {tile_axis(cell.x), tile_axis(cell.y)};
}

void set_bit(FreeMask& mask, std::size_t bit, bool value = true) {
    const auto flag = static_cast<std::uint8_t>(1u << (bit % 8));
    if (value) mask[bit / 8] |= flag;
    else mask[bit / 8] &= static_cast<std::uint8_t>(~flag);
}

WorldMasks invalidation_masks(const std::vector<Cell>& cells) {
    WorldMasks targets;
    Cell previous{};
    FreeMask* mask = nullptr;
    for (const auto cell : cells) {
        const auto tile = world_tile(cell);
        // Consecutive steps of a ray usually share the same tile.
        if (!mask || !(tile == previous)) {
            mask = &targets[tile];
            previous = tile;
        }
        set_bit(*mask, local_bit(tile, cell));
    }
    return targets;
}

bool contains_cell(const WorldMasks& masks, Cell cell) {
    const auto tile = world_tile(cell);
    const auto found = masks.find(tile);
    const auto bit = local_bit(tile, cell);
    return found != masks.end() && (found->second[bit / 8] & (1u << (bit % 8)));
}

bool same_pose(AnchorPose2D left, AnchorPose2D right) {
    return left.translation.x == right.translation.x && left.translation.y == right.translation.y
        && left.yaw == right.yaw;
}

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
    State(double size, Point origin, RasterExtent bounds, Mode evidence_mode)
        : projection(size, origin), resolution(size), lattice_origin(origin), initial_extent(bounds), mode(evidence_mode) {
        check_extent(bounds);
    }

    FreeSampling sampling_for(const RasterBatch& batch) const {
        //Compatible Legacy ray owners always use whole coverage.
        return mode == Mode::cells ? batch.sampling : FreeSampling::whole;
    }

    void project(Record& record, AnchorPose2D pose, const RasterBatch& batch) const {
        if (const auto* support = std::get_if<SupportGeometry>(&record.geometry)) {
            record.occupied = projection.support_projection(*support, pose);
        } else {
            const auto& tile = std::get<FreeTileGeometry>(record.geometry);
            record.free = projection.free_projection(tile, pose, sampling_for(batch));
        }
    }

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
        // Stage untouched masks too, but only on the cut that changes sampling.
        // Explicit replacements/deletions below override these copies.
        if (sampling_for(batch) != current.sampling) {
            for (const auto& [key, record] : members) {
                if (key.tile && !edits.count(key))
                    edits.emplace(key, std::make_unique<Record>(Record{record->anchor, record->geometry, {}, {}}));
            }
        }
        std::set<MemberKey> explicit_keys;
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
                project(*record, pose_for(poses, record->anchor), batch);
            }
        }
        return edits;
    }

    Reverse stage_reverse(const Members& edits, bool include_free = true) const {
        Reverse changed;
        const auto change_count = [](std::size_t& count, bool add) {
            if (add) {
                ++count;
            } else {
                --count;
            }
        };
        const std::vector<Cell> empty;
        for (const auto& entry : edits) {
            const auto& key = entry.first;
            const auto& value = entry.second;
            const auto found = members.find(key);
            const auto* old = found == members.end() ? nullptr : found->second.get();
            visit_changes(old ? old->occupied : empty, value ? value->occupied : empty, CellOrder{}, [&](Cell cell, bool add) {
                auto& ids = stage_value(changed, reverse, cell).support_ids;
                if (add) ids.insert(key.id);
                else ids.erase(key.id);
            });
            if (include_free) {
                visit_changes(old ? old->free.free : empty, value ? value->free.free : empty, CellOrder{}, [&](Cell cell, bool add) {
                    auto& counts = stage_value(changed, reverse, cell);
                    change_count(counts.free, add);
                    if (key.layer == FreeLayer::measured) change_count(counts.measured, add);
                    if (key.layer == FreeLayer::inferred) change_count(counts.inferred, add);
                });
            }
        }
        return changed;
    }

    void invalidate_free(Members& edits, const Anchors& poses, const RasterBatch& batch) const {
        const auto& hits = batch.transient_hits;
        // This lookup asks only whether supports occupy a cell. Free-only
        // changes cannot affect that answer; count them once at final staging.
        const auto staged = stage_reverse(edits, false);
        std::unordered_set<Cell, CellHash> occupied;
        occupied.reserve(hits.size());
        occupied.insert(hits.begin(), hits.end());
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
                project(*record, pose_for(poses, record->anchor), batch);
            }
        }
    }

    BitReverse stage_bits(const Members& edits, WorldMasks& coverage) const {
        BitReverse changed;
        using Overlap = FreeBitOverlap;
        const std::vector<Overlap> empty;
        const auto order = [](const Overlap& a, const Overlap& b) {
            if (a.local_cell.y != b.local_cell.y) return a.local_cell.y < b.local_cell.y;
            if (a.local_cell.x != b.local_cell.x) return a.local_cell.x < b.local_cell.x;
            if (a.target_cell.y != b.target_cell.y) return a.target_cell.y < b.target_cell.y;
            return a.target_cell.x < b.target_cell.x;
        };
        for (const auto& entry : edits) {
            const auto& key = entry.first;
            const auto& record = entry.second;
            if (!key.tile) continue;
            const auto found = members.find(key);
            const auto* old = found == members.end() ? nullptr : found->second.get();
            if (record) record->identity = old ? old->identity : std::make_shared<const MemberKey>(key);
            visit_changes(old ? old->free.overlaps : empty, record ? record->free.overlaps : empty, order,
                [&](const Overlap& overlap, bool add) {
                    auto& bits = stage_value(changed, bit_reverse, overlap.target_cell);
                    Bit bit{add ? record->identity : old->identity, local_bit(*key.tile, overlap.local_cell)};
                    if (add) bits.insert(std::move(bit));
                    else bits.erase(bit);
                    if (mode == Mode::cells && key.layer == FreeLayer::inferred) {
                        // A removal can leave another anchor or local bit on the same cell.
                        const bool present = add || std::any_of(bits.begin(), bits.end(), [](const Bit& other) {
                            return other.first->layer == FreeLayer::inferred;
                        });
                        const auto tile = world_tile(overlap.target_cell);
                        auto& mask = stage_value(coverage, inferred_coverage, tile);
                        set_bit(mask, local_bit(tile, overlap.target_cell), present);
                    }
                });
        }
        return changed;
    }

    void revoke_cell_inferred(Members& edits, const Anchors& poses, const RasterBatch& batch) const {
        const auto& cells = batch.inferred_invalidations;
        if (cells.empty()) return;
        const auto targets = invalidation_masks(cells);
        std::map<MemberKey, FreeMask> cleared;
        for (const auto& [tile, mask] : targets) {
            const auto covered = inferred_coverage.find(tile);
            if (covered == inferred_coverage.end()) continue;
            for (std::size_t i = 0; i < mask.size(); ++i) {
                auto hits = mask[i] & covered->second[i];
                for (auto bit = i * 8; hits; ++bit, hits >>= 1) {
                    if (!(hits & 1)) continue;
                    const Cell cell{tile.x * free_tile_side + static_cast<std::int64_t>(bit % free_tile_side),
                                    tile.y * free_tile_side + static_cast<std::int64_t>(bit / free_tile_side)};
                    for (const auto& [key, local] : bit_reverse.at(cell)) {
                        if (key->layer == FreeLayer::inferred && !edits.count(*key))
                            set_bit(cleared[*key], local);
                    }
                }
            }
        }
        // A moved or newly added tile must use its staged projection, never the old index.
        for (const auto& [key, record] : edits) {
            if (record && key.tile && key.layer == FreeLayer::inferred) {
                for (const auto& [world, local] : record->free.overlaps)
                    if (contains_cell(targets, world)) set_bit(cleared[key], local_bit(*key.tile, local));
            }
        }
        for (const auto& [key, bits] : cleared) {
            auto& record = edits[key];
            if (!record) {
                const auto& old = *members.at(key);
                record = std::make_unique<Record>(Record{old.anchor, old.geometry, {}, {}});
            }
            auto& mask = std::get<FreeTileGeometry>(record->geometry).active_mask;
            for (std::size_t i = 0; i < mask.size(); ++i) mask[i] &= static_cast<std::uint8_t>(~bits[i]);
            if (empty(mask)) {
                if (members.count(key)) record.reset();
                else edits.erase(key);
            } else project(*record, pose_for(poses, record->anchor), batch);
        }
    }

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
                    project(*record, pose_for(poses, ray.anchor_id), batch);
                    edits[key] = std::move(record);
                }
            }
        }
    }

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
    WorldMasks inferred_coverage;
    std::map<std::string, InferredRay> inferred;
    std::map<std::string, std::set<MemberKey>> inferred_members;
};

FixedRaster::FixedRaster(double resolution, Point lattice_origin, RasterExtent initial_extent, Mode mode)
    : state_(std::make_unique<State>(resolution, lattice_origin, initial_extent, mode)) {}

FixedRaster::~FixedRaster() = default;

bool FixedRaster::commit(const RasterBatch& batch) {
    return commit_impl(batch, false);
}

bool FixedRaster::commit_live(const RasterBatch& batch) {
    return commit_impl(batch, true);
}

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
        state.revoke_cell_inferred(edits, poses, batch);
    }
    state.revoke_inferred(edits, poses, batch);
    state.invalidate_free(edits, poses, batch);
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
    next.sampling = state.sampling_for(batch);
    next.content_changed = !poses.empty() || !inferred.empty() || !retired.empty()
        || !state.current.grid || !(next.grid->extent == state.current.grid->extent)
        || std::any_of(edits.begin(), edits.end(), [&](const auto& entry) {
            return entry.second || state.members.count(entry.first);
        });
    WorldMasks coverage;
    auto bits = state.stage_bits(edits, coverage);
    auto occupied = state.stage_occupied(reverse);

    publish(state.anchors, poses, [](const Anchor&) { return false; });
    publish(state.members, edits, [](const auto& record) { return !record; });
    publish(state.reverse, reverse, [](const auto& counts) { return counts.empty(); });
    publish(state.bit_reverse, bits, [](const auto& indexed) { return indexed.empty(); });
    publish(state.inferred_coverage, coverage, [](const FreeMask& mask) { return empty(mask); });
    publish(state.occupied_columns, occupied, [](const auto& rows) { return rows.empty(); });
    state.inferred.merge(inferred);
    publish(state.inferred_members, inferred_members, [](const auto&) { return false; });
    for (const auto& id : retired) {
        state.inferred.erase(id);
        state.inferred_members.erase(id);
    }
    state.current = std::move(next);
    return true;
}

const RasterCommit& FixedRaster::current() const noexcept {
    return state_->current;
}

std::optional<FreeMask> FixedRaster::free_mask(const std::string& anchor_id, Cell tile_index,
                                            FreeLayer layer, const std::string& source) const {
    const auto found = state_->members.find({anchor_id, tile_index, layer, source});
    if (found == state_->members.end()) {
        return std::nullopt;
    }
    return std::get<FreeTileGeometry>(found->second->geometry).active_mask;
}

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

std::vector<InferredRay> FixedRaster::inferred_rays() const {
    std::vector<InferredRay> result;
    for (const auto& [id, ray] : state_->inferred) result.push_back(ray);
    return result;
}

RasterCellEvidence FixedRaster::cell_evidence(Cell cell) const noexcept {
    const auto found = state_->reverse.find(cell);
    if (found == state_->reverse.end()) return {};
    const auto& c = found->second;
    return {c.measured != 0, c.inferred != 0, !c.support_ids.empty()};
}

std::vector<std::uint8_t> FixedRaster::classified_pixels() const {
    const auto& grid = *state_->current.grid;
    std::vector<std::uint8_t> result(grid.pixels.size(), 0);
    for (const auto& [cell, c] : state_->reverse)
        result[offset(grid.extent, cell)] = !c.support_ids.empty() ? 4 : c.measured ? 1 : c.inferred ? 2 : 0;
    return result;
}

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
