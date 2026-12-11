#pragma once

#include "fixed_projection.hpp"

#include <map>
#include <memory>

namespace minimal_vehicle::native {

struct RasterExtent {
    Cell lower;
    Cell upper;  // Exclusive, in persistent lattice coordinates.

    friend bool operator==(RasterExtent left, RasterExtent right) noexcept {
        return left.lower == right.lower && left.upper == right.upper;
    }
};

using FreeMask = decltype(FreeTileGeometry::active_mask);

enum class FreeLayer : std::uint8_t { legacy, measured, inferred };

struct InferredRay {
    std::string id;
    std::string anchor_id;
    RaySegment ray;
};

struct AnchoredSupport {
    std::string anchor_id;
    SupportGeometry geometry;
};

struct SupportEdit {
    std::string id;
    std::optional<AnchoredSupport> replacement;
};

struct FreeTileEdit {
    std::string anchor_id;
    Cell tile_index;
    // A complete replacement from already qualified fresh evidence, or deletion.
    std::optional<FreeMask> replacement;
    FreeLayer layer = FreeLayer::legacy;
    std::string source{};
};

struct RasterBatch {
    std::uint64_t expected_revision = 0;
    std::map<std::string, AnchorPose2D> anchor_poses;
    std::vector<SupportEdit> supports;
    std::vector<FreeTileEdit> free_tiles;
    std::optional<RasterExtent> minimum_extent;
    // Invalidate overlapping free bits without rendering these samples as O.
    std::vector<Cell> transient_hits;
    std::vector<InferredRay> inferred_rays{};
    std::vector<RaySegment> world_hits{};
};

struct RasterFreeTile {
    std::string anchor_id;
    Cell tile_index;
    FreeMask mask;
    FreeLayer layer = FreeLayer::legacy;
    std::string source{};
};

struct FixedGrid {
    RasterExtent extent;
    Point origin;
    std::uint64_t version;
    std::vector<std::uint8_t> pixels;  // Rows from the lower lattice y.
};

struct RasterCommit {
    std::uint64_t revision = 0;
    std::shared_ptr<const FixedGrid> grid;
    std::vector<Cell> dirty_tiles;  // Lattice tile coordinates, sorted x then y.
};

class FixedRaster {
public:
    FixedRaster(double resolution, Point lattice_origin, RasterExtent initial_extent);
    ~FixedRaster();

    // Single owner. A stale batch returns false; validation or capacity errors
    // throw. On either failure the last published cut and masks are untouched.
    bool commit(const RasterBatch& batch);
    const RasterCommit& current() const noexcept;
    std::optional<FreeMask> free_mask(const std::string& anchor_id, Cell tile_index,
                                    FreeLayer layer = FreeLayer::legacy, const std::string& source = {}) const;
    std::vector<RasterFreeTile> free_tiles() const;
    std::vector<RasterFreeTile> classified_free_tiles() const;
    std::vector<InferredRay> inferred_rays() const;
    std::optional<std::vector<std::string>> nearby_supports(RasterExtent bounds,
                                                           std::size_t limit = 8) const;

private:
    friend class StableEvidence;
    // Fresh live inference is optional at source capacity. Strict commit and
    // checkpoint restoration never use this admission policy.
    bool commit_live(const RasterBatch& batch);
    bool commit_impl(const RasterBatch& batch, bool defer_new_inferred);
    struct State;
    std::unique_ptr<State> state_;
};

}  // namespace minimal_vehicle::native
