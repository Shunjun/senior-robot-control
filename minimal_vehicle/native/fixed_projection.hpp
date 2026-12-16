#pragma once

#include "free_evidence.hpp"

#include <array>
#include <stdexcept>

namespace minimal_vehicle::native {

struct ProjectionLimit : std::length_error {
    using std::length_error::length_error;
};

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

//Compatible Whole coverage remains the support-removal and historical replay rule.
enum class FreeSampling { whole, center };

struct FreeTileProjection {
    std::vector<Cell> free;
    // Includes partial overlap. In local bit order, then target row and column.
    std::vector<FreeBitOverlap> overlaps;
};

// Reduce retained independent members for one target cell.
enum class OccupancyValue : std::uint8_t { free = 0, occupied = 100, unknown = 255 };

constexpr OccupancyValue raster_value(bool has_support, bool has_free) noexcept {
    if (has_support) {
        return OccupancyValue::occupied;
    }
    return has_free ? OccupancyValue::free : OccupancyValue::unknown;
}

class FixedProjection {
public:
    // The lattice origin remains fixed when a dense view grows.
    FixedProjection(double resolution_m, Point lattice_origin);

    Cell cell_at(Point world) const;

    // The output is relative to the lattice, sorted by x then y. The caller
    // pairs it with the immutable member identity from the same anchor cut.
    std::vector<Cell> support_projection(const SupportGeometry& support, AnchorPose2D pose) const;
    FreeTileProjection free_projection(const FreeTileGeometry& tile, AnchorPose2D pose,
                                       FreeSampling sampling = FreeSampling::whole) const;

private:
    double resolution_;
    Point origin_;
};

}  // namespace minimal_vehicle::native
