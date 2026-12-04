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
    bool operator()(Cell left, Cell right) const noexcept {
        return left.x < right.x || (left.x == right.x && left.y < right.y);
    }
};

struct MemberKey {
    std::string id;  // Support ID, or anchor ID for a free tile.
    std::optional<Cell> tile;

    friend bool operator<(const MemberKey& left, const MemberKey& right) noexcept {
        if (left.tile.has_value() != right.tile.has_value()) {
            return !left.tile;
        }
        if (left.id != right.id) {
            return left.id < right.id;
        }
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
};

struct Contributors {
    std::set<std::string> support_ids;
    std::size_t free = 0;

    bool empty() const noexcept { return support_ids.empty() && !free; }
    std::uint8_t pixel() const noexcept {
        return static_cast<std::uint8_t>(raster_value(!support_ids.empty(), free != 0));
    }
};

using Members = std::map<MemberKey, std::unique_ptr<Record>>;
using Anchors = std::map<std::string, Anchor>;
using Reverse = std::map<Cell, Contributors, CellOrder>;
using Bit = std::pair<MemberKey, std::size_t>;
using BitReverse = std::map<Cell, std::set<Bit>, CellOrder>;

std::uint64_t axis_size(std::int64_t lower, std::int64_t upper) {
    if (lower >= upper) {
        throw std::length_error("coverage_limit: fixed extent");
    }
    return static_cast<std::uint64_t>(upper) - static_cast<std::uint64_t>(lower);
}

void check_extent(RasterExtent bounds) {
    const auto width = axis_size(bounds.lower.x, bounds.upper.x);
    const auto height = axis_size(bounds.lower.y, bounds.upper.y);
    if (width > max_grid_side || height > max_grid_side || width > max_grid_cells / height) {
        throw std::length_error("coverage_limit: fixed extent");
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
    State(double size, Point origin, RasterExtent bounds)
        : projection(size, origin), resolution(size), lattice_origin(origin), initial_extent(bounds) {
        check_extent(bounds);
    }

    void project(Record& record, AnchorPose2D pose) const {
        if (const auto* support = std::get_if<SupportGeometry>(&record.geometry)) {
            record.occupied = projection.support_projection(*support, pose);
        } else {
            record.free = projection.free_projection(std::get<FreeTileGeometry>(record.geometry), pose);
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
            const MemberKey key{edit.anchor_id, edit.tile_index};
            check_key(key);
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

    Reverse stage_reverse(const Members& edits) const {
        Reverse changed;
        const auto change_count = [](std::size_t& count, bool add) {
            if (add) {
                ++count;
            } else {
                --count;
            }
        };
        const auto adjust = [&](const MemberKey& key, const Record& value, bool add) {
            for (const auto cell : value.occupied) {
                auto& ids = stage_value(changed, reverse, cell).support_ids;
                if (add) {
                    ids.insert(key.id);
                } else {
                    ids.erase(key.id);
                }
            }
            for (const auto cell : value.free.free) {
                change_count(stage_value(changed, reverse, cell).free, add);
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

    void invalidate_free(Members& edits, const Anchors& poses, const std::vector<Cell>& hits) const {
        const auto staged = stage_reverse(edits);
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
                for (const auto& [key, bit] : prior->second) {
                    if (edits.find(key) == edits.end()) {
                        clear[key].insert(bit);
                    }
                }
            }
        }
        for (const auto& [key, record] : edits) {
            if (record && key.tile) {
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

    BitReverse stage_bits(const Members& edits) const {
        BitReverse changed;
        const auto adjust = [&](const MemberKey& key, const Record& record, bool add) {
            for (const auto& [target, local] : record.free.overlaps) {
                auto& bits = stage_value(changed, bit_reverse, target);
                Bit bit{key, local_bit(*key.tile, local)};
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
                adjust(key, *record, true);
            }
        }
        return changed;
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
    RasterCommit current;
    Members members;
    Anchors anchors;
    Reverse reverse;
    BitReverse bit_reverse;
};

FixedRaster::FixedRaster(double resolution, Point lattice_origin, RasterExtent initial_extent)
    : state_(std::make_unique<State>(resolution, lattice_origin, initial_extent)) {}

FixedRaster::~FixedRaster() = default;

bool FixedRaster::commit(const RasterBatch& batch) {
    auto& state = *state_;
    if (batch.expected_revision != state.current.revision) {
        return false;
    }
    if (state.current.revision == std::numeric_limits<std::uint64_t>::max()) {
        throw std::overflow_error("raster cut revision exhausted");
    }
    Anchors poses;
    auto edits = state.stage_members(batch, poses);
    state.invalidate_free(edits, poses, batch.transient_hits);
    auto reverse = state.stage_reverse(edits);
    auto next = state.stage_grid(reverse, batch);
    auto bits = state.stage_bits(edits);
    for (const auto& [key, record] : edits) {
        if (const auto old = state.members.find(key); old != state.members.end()) {
            stage_value(poses, state.anchors, old->second->anchor).members.erase(key);
        }
        if (record) {
            stage_value(poses, state.anchors, record->anchor).members.insert(key);
        }
    }

    publish(state.anchors, poses, [](const Anchor&) { return false; });
    publish(state.members, edits, [](const auto& record) { return !record; });
    publish(state.reverse, reverse, [](const auto& counts) { return counts.empty(); });
    publish(state.bit_reverse, bits, [](const auto& indexed) { return indexed.empty(); });
    state.current = std::move(next);
    return true;
}

const RasterCommit& FixedRaster::current() const noexcept {
    return state_->current;
}

std::optional<FreeMask> FixedRaster::free_mask(const std::string& anchor_id, Cell tile_index) const {
    const auto found = state_->members.find({anchor_id, tile_index});
    if (found == state_->members.end()) {
        return std::nullopt;
    }
    return std::get<FreeTileGeometry>(found->second->geometry).active_mask;
}

std::vector<RasterFreeTile> FixedRaster::free_tiles() const {
    std::vector<RasterFreeTile> result;
    for (const auto& [key, record] : state_->members) {
        if (key.tile) {
            result.push_back({key.id, *key.tile,
                              std::get<FreeTileGeometry>(record->geometry).active_mask});
        }
    }
    return result;
}

std::optional<std::vector<std::string>> FixedRaster::nearby_supports(RasterExtent bounds,
                                                                    std::size_t limit) const {
    const auto columns = axis_size(bounds.lower.x, bounds.upper.x);
    const auto rows = axis_size(bounds.lower.y, bounds.upper.y);
    if (columns > 8192 / rows) {
        return std::nullopt;
    }
    std::set<std::string> ids;
    for (auto y = bounds.lower.y; y < bounds.upper.y; ++y) {
        for (auto x = bounds.lower.x; x < bounds.upper.x; ++x) {
            if (const auto found = state_->reverse.find({x, y}); found != state_->reverse.end()) {
                ids.insert(found->second.support_ids.begin(), found->second.support_ids.end());
                if (ids.size() > limit) {
                    return std::nullopt;
                }
            }
        }
    }
    return std::vector<std::string>(ids.begin(), ids.end());
}

}  // namespace minimal_vehicle::native
