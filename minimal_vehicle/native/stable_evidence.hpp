#pragma once

#include "fixed_raster.hpp"
#include "geometry_tracker.hpp"

namespace minimal_vehicle::native {

struct StableGraphCut {
    std::uint64_t sequence;
    std::string reference_generation;
    std::string anchor_digest;
    std::map<std::string, AnchorPose2D> anchors;
    std::optional<RasterExtent> minimum_extent;
};

struct StableBasis {
    std::uint64_t graph_sequence;
    std::string anchor_id;
    AnchorPose2D odom_basis;
};

struct StableSupport {
    AnchoredSupport member;
    std::vector<Point> local_summary;
    GeometryScanKey first_key;
    GeometryScanKey last_key;
    std::string profile_id;
    std::string evidence_digest;
    std::uint64_t created_revision;
    std::uint64_t updated_revision;
};

enum class StableFrameStatus { applied, duplicate, stale_cut, capacity };

struct StableFrameResult {
    StableFrameStatus status;
    GeometryStatus geometry;
    bool association_unresolved;
    const char* rejection = nullptr;
};

struct StableCheckpoint {
    StableGraphCut graph;
    Point lattice_origin;
    RasterExtent extent;
    std::uint64_t cut_revision;
    std::uint64_t evidence_revision;
    std::uint64_t support_high_water;
    std::uint64_t raster_checksum;
    std::map<std::string, StableSupport> supports;
    std::vector<RasterFreeTile> free_tiles;
    std::vector<InferredRay> inferred_rays{};
    std::uint32_t format_version = 2;
    //Compatible: v1/v2 are always 5cm; v3/v4 share the 3cm cell layout.
    double resolution_m = free_cell_size_m;

    // v5 carries only persistent classes, in the same row order as .fixed-grid.
    std::vector<std::uint8_t> packed_cells{};
    std::uint8_t lidar_format = 0;  // Preserve v3 whole-cell vs v4 center projection.

    // Only a split lidar checkpoint may enter a single-layer restore.
    bool cell_format() const noexcept { return format_version == 3 || format_version == 4; }
    bool cell_layout() const noexcept { return cell_format() || format_version == 5; }
};

StableCheckpoint bind_depth(StableCheckpoint lidar_cut, const std::vector<std::uint8_t>& lidar,
                            const std::vector<std::uint8_t>& stable_depth);
// Restore the returned lidar cut against the loaded graph before installing depth.
std::pair<StableCheckpoint, std::vector<std::uint8_t>> split_checkpoint(StableCheckpoint cut);

std::vector<std::uint8_t> encode_checkpoint(const StableCheckpoint& checkpoint);
StableCheckpoint decode_checkpoint(const std::vector<std::uint8_t>& bytes);

class StableEvidence {
public:
    StableEvidence(Point lattice_origin, RasterExtent initial_extent);
    ~StableEvidence();

    StableCheckpoint capture_checkpoint() const;
    // The caller verifies the loaded graph files and SDK receipt. This checks
    // the complete supplied anchor table and builds a fresh in-process owner.
    static std::unique_ptr<StableEvidence> restore_checkpoint(const StableCheckpoint& checkpoint,
                                                               const StableGraphCut& loaded);

    // One owner supplies complete verified graph cuts and prequalified scans.
    bool apply_graph(std::uint64_t expected_revision, const StableGraphCut& graph);
    StableFrameResult consume(std::uint64_t expected_revision, const StableBasis& basis,
                              const GeometryScan& scan, const GeometryProfile* profile,
                              std::uint64_t now_steady_ns, bool check_historical_deadline = false);

    std::uint64_t revision() const noexcept;
    std::uint64_t evidence_revision() const noexcept;
    // Latest applied watermark that changed persistent content. Runtime-only;
    // the next real checkpoint still carries the latest evidence/cut watermarks.
    std::uint64_t persistent_revision() const noexcept;
    const RasterCommit& raster() const noexcept;
    const std::map<std::string, StableSupport>& supports() const noexcept;
    std::vector<RasterFreeTile> free_tiles() const;
    std::vector<std::string> bound_support_ids() const;

private:
    struct State;
    std::unique_ptr<State> state_;
};

}  // namespace minimal_vehicle::native
