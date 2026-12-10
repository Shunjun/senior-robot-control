#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace minimal_vehicle::native {

struct Cell {
    std::int64_t x;
    std::int64_t y;

    friend bool operator==(Cell left, Cell right) noexcept {
        return left.x == right.x && left.y == right.y;
    }
};

struct Point {
    double x;
    double y;
};

// Both points are projected into the trigger anchor.
struct RaySegment {
    Point origin;
    Point endpoint;
};

struct ScanSource {
    std::string backend_boot;
    std::string bridge_boot_id;
    std::uint64_t capture_generation;
    std::uint64_t clock_generation;
};

// ScanKey.source and the three fields of VerifiedBasis used by the old window.
struct AnchorScope {
    ScanSource source;
    std::string reference_generation;
    std::string anchor_digest;
    std::string anchor_id;

    friend bool operator==(const AnchorScope& left, const AnchorScope& right) noexcept;
};

struct FreeFrame {
    std::uint64_t ros_stamp_ns;
    std::uint64_t sample_steady_ns;
    AnchorScope scope;
    std::vector<RaySegment> hits;
    std::vector<RaySegment> clears{};
};

inline constexpr double free_cell_size_m = 0.05;

enum class FrameStatus {
    applied,
    repeated_or_older,
    ray_capacity,
    scan_capacity,
    confidence_capacity,
    invalid_ray,
};

struct FreeUpdate {
    FrameStatus status;
    std::vector<Cell> qualified;
};

class FreeEvidence {
public:
    // Resolve unseen cells against the immutable map cut associated with this
    // frame. Return the corresponding legacy belief, restored occupied prior
    // of 5, or unknown prior of 0, as selected by the paired cut's raster.
    using InitialBelief = std::function<double(const AnchorScope&, Cell)>;

    // Single owner, serial calls. Failure leaves the scope, stamp and
    // confidence untouched. Qualified cells are frame-local and unordered.
    FreeUpdate update(const FreeFrame& frame, const InitialBelief& initial_belief);

private:
    struct CellHash {
        std::size_t operator()(Cell cell) const noexcept;
    };

    struct NoReturnRun {
        std::uint64_t last_stamp = 0;
        unsigned count = 0;
    };

    struct Confidence {
        double belief;
        unsigned count = 0;
        std::optional<std::uint64_t> first_free_ns;
        NoReturnRun no_return{};
    };

    std::optional<AnchorScope> scope_;
    std::uint64_t last_ros_stamp_ns_ = 0;
    std::unordered_map<Cell, Confidence, CellHash> cells_;
};

namespace detail {

// Ordered cells, including both ends for ordinary segments. The old corner
// tie and traversal guard are part of the replay contract.
FrameStatus segment_cells(const RaySegment& ray, double size, std::vector<Cell>& cells);

}  // namespace detail
}  // namespace minimal_vehicle::native
