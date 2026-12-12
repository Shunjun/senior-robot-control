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
    // 按横纵顺序归档整数单元索引。
    template<class A> void runtime_fields(A& a) { a(x,y); }

    // 两轴索引都相同时视为同一单元。
    friend bool operator==(Cell left, Cell right) noexcept {
        return left.x == right.x && left.y == right.y;
    }
};

struct Point {
    double x;
    double y;
    // 归档平面点的两个坐标分量。
    template<class A> void runtime_fields(A& a) { a(x,y); }
};

// Both points are projected into the trigger anchor.
struct RaySegment {
    Point origin;
    Point endpoint;
    // 按射线方向依次归档起点与终点。
    template<class A> void runtime_fields(A& a) { a(origin,endpoint); }
};

struct ScanSource {
    std::string backend_boot;
    std::string bridge_boot_id;
    std::uint64_t capture_generation;
    std::uint64_t clock_generation;
    // 保存采集进程身份和采集、时钟代次。
    template<class A> void runtime_fields(A& a) { a(backend_boot,bridge_boot_id,capture_generation,clock_generation); }
};

// ScanKey.source and the three fields of VerifiedBasis used by the old window.
struct AnchorScope {
    ScanSource source;
    std::string reference_generation;
    std::string anchor_digest;
    std::string anchor_id;
    // 记录来源、参考系和锚点以隔离不同证据作用域。
    template<class A> void runtime_fields(A& a) { a(source,reference_generation,anchor_digest,anchor_id); }

    // 检查两份空闲观测能否沿用同一锚点历史。
    friend bool operator==(const AnchorScope& left, const AnchorScope& right) noexcept;
};

struct FreeFrame {
    std::uint64_t ros_stamp_ns;
    std::uint64_t sample_steady_ns;
    AnchorScope scope;
    std::vector<RaySegment> hits;
    std::vector<RaySegment> clears{};
    std::string geometry_id{};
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
    std::vector<Cell> measured{};
    struct Inferred {
        RaySegment ray;
        std::vector<Cell> cells;
        std::string ray_id{};
        std::uint64_t path_digest = 0;
    };
    std::vector<Inferred> inferred{};
    std::vector<Cell> inferred_cells{};
};

class FreeEvidence {
public:
    enum class Mode { legacy_rays, cells };
    //Compatible: the default remains the historical 5cm/ray-source window.
    // 按单元边长和证据模式建立空闲累积器。
    explicit FreeEvidence(double resolution_m = free_cell_size_m, Mode mode = Mode::legacy_rays);
    // Resolve unseen cells against the immutable map cut associated with this
    // frame. Return the corresponding legacy belief, restored occupied prior
    // of 5, or unknown prior of 0, as selected by the paired cut's raster.
    using InitialBelief = std::function<double(const AnchorScope&, Cell)>;

    // Single owner, serial calls. Failure leaves the scope, stamp and
    // confidence untouched. Qualified cells are frame-local and unordered.
    // 结合先验更新一帧命中及清空路径并返回合格单元。
    FreeUpdate update(const FreeFrame& frame, const InitialBelief& initial_belief);
    // 撤销指定单元的无回波历史。
    void revoke_inferred(const std::vector<Cell>& cells) noexcept;
    // Capture from the single owner or an owned immutable value copy.
    // 限量导出继续累积所需的运行时数据。
    std::vector<std::uint8_t> encode_runtime(std::size_t max_bytes) const;
    // 在给定预算内还原空闲累积器。
    static FreeEvidence restore_runtime(const std::vector<std::uint8_t>& bytes, std::size_t max_bytes);

private:
    struct CellHash {
        // 由单元坐标生成哈希表键值。
        std::size_t operator()(Cell cell) const noexcept;
    };

    struct NoReturnRun {
        std::uint64_t last_stamp = 0;
        unsigned count = 0;
        // 记录最后时间和连续无回波次数。
        template<class A> void runtime_fields(A& a) { a(last_stamp,count); }
    };

    struct Confidence {
        double belief;
        unsigned count = 0;
        std::optional<std::uint64_t> first_free_ns;
        NoReturnRun no_return{};
        Point direction{};
        double radius = 0;
        // 保存置信度、空闲时间窗及射线方向和半径。
        template<class A> void runtime_fields(A& a) { a(belief,count,first_free_ns,no_return,direction,radius); }
    };
    struct RayConfidence {
        RaySegment ray;
        NoReturnRun run;
        std::string geometry_id;
        // 归档射线几何、连续计数和几何身份。
        template<class A> void runtime_fields(A& a) { a(ray,run,geometry_id); }
    };

    std::optional<AnchorScope> scope_;
    std::uint64_t last_ros_stamp_ns_ = 0;
    std::unordered_map<Cell, Confidence, CellHash> cells_;
    std::unordered_map<std::string, RayConfidence> rays_;
    double resolution_;
    Mode mode_;
};

namespace detail {

// Ordered cells, including both ends for ordinary segments. The old corner
// tie and traversal guard are part of the replay contract.
// 按原始步进规则列出线段经过的单元。
FrameStatus segment_cells(const RaySegment& ray, double size, std::vector<Cell>& cells);
// 为证据更新生成受终点限制的单元序列。
FrameStatus evidence_cells(const RaySegment& ray, double size, std::vector<Cell>& cells);
// 按量化起终点区分无回波路径。
std::string ray_identity(const RaySegment& ray);
// A hit on the same oriented geometric line occludes the old ray's suffix.
// Correspondence uses the existing raster footprint, not array indices.
// 判断命中能否截断推断路径并返回截断距离。
std::optional<double> occlusion_distance(const RaySegment& ray, const RaySegment& hit);

}  // namespace detail
}  // namespace minimal_vehicle::native
