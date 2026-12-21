#pragma once

#include <cstdint>
#include <array>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace minimal_vehicle::native {

struct Cell {
    std::int64_t x;
    std::int64_t y;
    template<class A> void runtime_fields(A& a) { a(x,y); }

    friend bool operator==(Cell left, Cell right) noexcept {
        return left.x == right.x && left.y == right.y;
    }
};

struct Point {
    double x;
    double y;
    template<class A> void runtime_fields(A& a) { a(x,y); }
};

// Both points are projected into the trigger anchor.
struct RaySegment {
    Point origin;
    Point endpoint;
    template<class A> void runtime_fields(A& a) { a(origin,endpoint); }
};

struct ScanSource {
    std::string backend_boot;
    std::string bridge_boot_id;
    std::uint64_t capture_generation;
    std::uint64_t clock_generation;
    template<class A> void runtime_fields(A& a) { a(backend_boot,bridge_boot_id,capture_generation,clock_generation); }
};

// ScanKey.source and the three fields of VerifiedBasis used by the old window.
struct AnchorScope {
    ScanSource source;
    std::string reference_generation;
    std::string anchor_digest;
    std::string anchor_id;
    template<class A> void runtime_fields(A& a) { a(source,reference_generation,anchor_digest,anchor_id); }

    friend bool operator==(const AnchorScope& left, const AnchorScope& right) noexcept;
};

struct FreeFrame {
    std::uint64_t ros_stamp_ns;
    std::uint64_t sample_steady_ns;
    AnchorScope scope;
    std::vector<RaySegment> hits;
    std::vector<RaySegment> clears{};
    std::string geometry_id{};
    // Uncertainty blocks inference everywhere, and measured votes on stable obstacles.
    std::vector<Cell> protected_cells{};
    std::vector<Cell> protected_obstacles{};
    //Compatible Through v2 the entire uncertainty footprint counted as hits.
    bool protection_as_hits = false;
    // Separate physical return from the excluded end of a measured prefix.
    bool bounded = false;
    std::vector<Cell> physical_hits{};
};

inline constexpr std::int64_t max_ray_distance = 8190;
inline constexpr double free_cell_size_m = 0.05;

enum class FrameStatus {
    applied,
    repeated_or_older,
    ray_capacity,
    invalid_ray = 5,  //Compatible Preserve the replay trace status code.
};

struct FreeUpdate {
    FrameStatus status;
    std::vector<Cell> qualified;
    std::vector<Cell> measured{};
    struct Inferred {
        RaySegment ray;
        std::vector<Cell> cells;
        std::string ray_id{};
        std::uint64_t path_digest = 0;
    };
    std::vector<Inferred> inferred{};
    std::vector<Cell> inferred_cells{};
    // Broad phase only. Pages touched by finite returns, including their
    // endpoints. A page is never itself evidence of free space.
    struct HitPage { Cell page; std::size_t ray; };
    std::vector<HitPage> hit_pages{};
};

struct FreeFrameTiming {
    double trace_ms = 0;
    double aggregate_ms = 0;
    double prior_ms = 0;
    double stage_ms = 0;
    double write_ms = 0;
    double finish_ms = 0;
};

class FreeEvidence {
public:
    enum class Mode { legacy_rays, cells };
    //Compatible: the default remains the historical 5cm/ray-source window.
    explicit FreeEvidence(double resolution_m = free_cell_size_m, Mode mode = Mode::legacy_rays);
    // Resolve unseen cells against the immutable map cut associated with this
    // frame. Return the corresponding legacy belief, restored occupied prior
    // of 5, or unknown prior of 0, as selected by the paired cut's raster.
    using InitialBelief = std::function<double(const AnchorScope&, Cell)>;

    // Single owner, serial calls. Failure leaves the scope, stamp and
    // confidence untouched. Qualified cells are frame-local and unordered.
    FreeUpdate update(const FreeFrame& frame, const InitialBelief& initial_belief,
                      FreeFrameTiming* timing = nullptr);
    void revoke_inferred(const std::vector<Cell>& cells);
    // Capture from the single owner or an owned immutable value copy.
    std::vector<std::uint8_t> encode_runtime(std::size_t max_bytes) const;
    static FreeEvidence restore_runtime(const std::vector<std::uint8_t>& bytes, std::size_t max_bytes);

private:
    struct CellHash {
        std::size_t operator()(Cell cell) const noexcept;
    };

    struct NoReturnRun {
        std::uint64_t last_stamp = 0;
        unsigned count = 0;
        template<class A> void runtime_fields(A& a) { a(last_stamp,count); }
    };

    struct Confidence {
        double belief;
        unsigned count = 0;
        std::optional<std::uint64_t> first_free_ns;
        NoReturnRun no_return{};
        Point direction{};
        double radius = 0;
        template<class A> void runtime_fields(A& a) { a(belief,count,first_free_ns,no_return,direction,radius); }
    };
    struct RayConfidence {
        RaySegment ray;
        NoReturnRun run;
        std::string geometry_id;
        template<class A> void runtime_fields(A& a) { a(ray,run,geometry_id); }
    };

    std::optional<AnchorScope> scope_;
    std::uint64_t last_ros_stamp_ns_ = 0;
    using ConfidenceMap = std::unordered_map<Cell, Confidence, CellHash>;
    struct ConfidencePage {
        static constexpr std::uint16_t absent = 0xffff;
        std::array<std::uint16_t, 1024> index;
        std::vector<std::pair<Cell, Confidence>> values;
        ConfidencePage() { index.fill(absent); }
        static std::size_t offset(Cell cell) noexcept;
        const Confidence* find(Cell cell) const noexcept;
        Confidence& at(Cell cell);
        void emplace(Cell cell, const Confidence& value);
    };
    using Pages = std::unordered_map<Cell, std::shared_ptr<ConfidencePage>, CellHash>;
    Pages pages_;
    std::size_t cell_count_ = 0;
    static Cell page_key(Cell cell) noexcept;
    const Confidence* confidence(Cell cell) const noexcept;
    Confidence& mutable_confidence(Cell cell);
    Pages stage_pages(const std::vector<Cell>& touched, const ConfidenceMap& added, bool retain) const;
    std::unordered_map<std::string, RayConfidence> rays_;
    double resolution_;
    Mode mode_;
};

namespace detail {

// Ordered cells, including both ends for ordinary segments. The old corner
// tie and traversal guard are part of the replay contract.
FrameStatus segment_cells(const RaySegment& ray, double size, std::vector<Cell>& cells);
FrameStatus evidence_cells(const RaySegment& ray, double size, std::vector<Cell>& cells);
std::string ray_identity(const RaySegment& ray);
// A hit on the same oriented geometric line occludes the old ray's suffix.
// Correspondence uses the existing raster footprint, not array indices.
std::optional<double> occlusion_distance(const RaySegment& ray, const RaySegment& hit);

}  // namespace detail
}  // namespace minimal_vehicle::native
