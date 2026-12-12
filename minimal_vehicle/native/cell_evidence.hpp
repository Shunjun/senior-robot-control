#pragma once

#include "stable_evidence.hpp"
#include <variant>

namespace minimal_vehicle::native {

enum class CellClass { unknown = 0, measured_free = 1, inferred_free = 2, candidate_obstacle = 3, stable_obstacle = 4 };

std::vector<std::uint8_t> encode_cell_display(const FixedGrid& grid, double resolution, std::uint64_t graph_sequence);

// Core-only classifications. These are evidence bits, never ROS occupancy values.
struct CellEvidenceBits {
    bool measured = false;
    bool inferred = false;
    bool candidate = false;
    bool stable = false;

    CellClass classification() const noexcept {
        if (stable) return CellClass::stable_obstacle;
        if (candidate) return CellClass::candidate_obstacle;
        if (measured) return CellClass::measured_free;
        return inferred ? CellClass::inferred_free : CellClass::unknown;
    }
};

// A separate, bounded runtime member; never part of the persistent cell raster.
struct CellRuntimeBinding {
    std::string map_id;
    std::uint64_t content_generation = 0, watermark = 0;
    std::string fixed_sha256, evidence_epoch;
    template<class A> void runtime_fields(A& a) { a(map_id,content_generation,watermark,fixed_sha256,evidence_epoch); }
};
class CellRuntimeCut {
public:
    std::vector<std::uint8_t> encode(const CellRuntimeBinding&, std::size_t max_bytes) const;
private:
    struct Data;
    std::shared_ptr<const Data> data_;
    explicit CellRuntimeCut(std::shared_ptr<const Data> data) : data_(std::move(data)) {}
    friend class CellEvidence;
};

// New-map owner; historical 5cm checkpoints remain owned by StableEvidence.
class CellEvidence {
public:
    CellEvidence(Point lattice_origin, RasterExtent initial_extent, double resolution_m = .03);
    ~CellEvidence();

    bool apply_graph(std::uint64_t expected_revision, const StableGraphCut& graph);
    StableFrameResult consume(std::uint64_t expected_revision, const StableBasis& basis,
                              const GeometryScan& scan, const GeometryProfile* profile,
                              std::uint64_t now_steady_ns, bool check_historical_deadline = false);

    CellEvidenceBits cell(Cell world_lattice_cell) const noexcept;
    const RasterCommit& raster() const noexcept;
    std::vector<RasterFreeTile> free_tiles() const;
    std::uint64_t revision() const noexcept;
    std::uint64_t persistent_revision() const noexcept;
    std::uint64_t evidence_revision() const noexcept;
    const std::shared_ptr<const FixedGrid>& display_grid() const;
    std::vector<std::uint8_t> persistent_pixels() const;
    StableCheckpoint capture_checkpoint() const;
    CellRuntimeCut capture_runtime() const;
    static std::unique_ptr<CellEvidence> restore_checkpoint(const StableCheckpoint&, const StableGraphCut&,
        const std::vector<std::uint8_t>& runtime, const CellRuntimeBinding&, std::size_t max_bytes);
    static std::unique_ptr<CellEvidence> restore_checkpoint(const StableCheckpoint&, const StableGraphCut& loaded);

private:
    struct State;
    std::unique_ptr<State> state_;
};

// Dispatch only: exactly one evidence owner, no extra store or checkpoint authority.
class MappingEvidence {
public:
    MappingEvidence();
    static std::unique_ptr<MappingEvidence> historical_empty();
    static std::unique_ptr<MappingEvidence> restore_checkpoint(const StableCheckpoint&, const StableGraphCut&);
    bool cell_mode() const noexcept;
    double resolution() const noexcept;
    std::uint64_t revision() const;
    std::uint64_t evidence_revision() const;
    std::uint64_t persistent_revision() const;
    const RasterCommit& raster() const;
    const std::shared_ptr<const FixedGrid>& preview_grid() const;
    std::vector<std::uint8_t> persistent_pixels() const;
    StableCheckpoint capture_checkpoint() const;
    CellRuntimeCut capture_runtime() const;
    static std::unique_ptr<MappingEvidence> restore_checkpoint(const StableCheckpoint&, const StableGraphCut&,
        const std::vector<std::uint8_t>&, const CellRuntimeBinding&, std::size_t max_bytes);
    bool apply_graph(std::uint64_t, const StableGraphCut&);
    StableFrameResult consume(std::uint64_t, const StableBasis&, const GeometryScan&, const GeometryProfile*,
                              std::uint64_t now, bool historical_deadline = false);
private:
    using Owner = std::variant<std::unique_ptr<CellEvidence>, std::unique_ptr<StableEvidence>>;
    explicit MappingEvidence(Owner owner) : owner_(std::move(owner)) {}
    Owner owner_;
};

}  // namespace minimal_vehicle::native
