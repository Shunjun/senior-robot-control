#pragma once

#include "free_evidence.hpp"

#include <array>

namespace minimal_vehicle::native {

struct AnchorPose2D {
    Point translation;
    double yaw;
};

struct SupportGeometry {
    double resolution_m;
    std::vector<Cell> local_cells;
    std::vector<Point> local_endpoints;
};

inline constexpr int free_tile_side = 32;

struct FreeTileGeometry {
    double resolution_m;
    Cell tile_index;
    std::array<std::uint8_t, free_tile_side * free_tile_side / 8> active_mask{};
};

struct FreeBitOverlap {
    Cell target_cell;
    Cell local_cell;
};

struct FreeTileProjection {
    std::vector<Cell> free;
    // Includes partial overlap. In local bit order, then target row and column.
    std::vector<FreeBitOverlap> overlaps;
};

// Reduce retained independent members for one target cell.
enum class OccupancyValue : std::uint8_t { free = 0, occupied = 100, unknown = 255 };

// 有支撑时判占用，否则只有完整空闲覆盖才判空闲。
constexpr OccupancyValue raster_value(bool has_support, bool has_full_free) noexcept {
    if (has_support) {
        return OccupancyValue::occupied;
    }
    return has_full_free ? OccupancyValue::free : OccupancyValue::unknown;
}

class FixedProjection {
public:
    // The lattice origin remains fixed when a dense view grows.
    // 固定单元边长和世界原点，供后续投影共用。
    FixedProjection(double resolution_m, Point lattice_origin);

    // 定位世界点所属的晶格单元。
    Cell cell_at(Point world) const;

    // The output is relative to the lattice, sorted by x then y. The caller
    // pairs it with the immutable member identity from the same anchor cut.
    // 将锚点支撑几何映射为排序去重的占用格。
    std::vector<Cell> support_projection(const SupportGeometry& support, AnchorPose2D pose) const;
    // 投影空闲掩码并同时保留部分重叠来源。
    FreeTileProjection free_projection(const FreeTileGeometry& tile, AnchorPose2D pose) const;

private:
    double resolution_;
    Point origin_;
};

}  // namespace minimal_vehicle::native
