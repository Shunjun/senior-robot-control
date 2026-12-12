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
    //Compatible: v1/v2 are always 5cm; v3 is explicitly 3cm cell evidence.
    double resolution_m = free_cell_size_m;
};

// 将稳定证据检查点转换成版本化二进制数据。
std::vector<std::uint8_t> encode_checkpoint(const StableCheckpoint& checkpoint);
// 从二进制数据还原并检查稳定检查点。
StableCheckpoint decode_checkpoint(const std::vector<std::uint8_t>& bytes);

class StableEvidence {
public:
    // 在指定原点及初始边界建立历史证据地图。
    StableEvidence(Point lattice_origin, RasterExtent initial_extent);
    // 释放内部地图和跟踪状态。
    ~StableEvidence();

    // 冻结当前图及其可持久化证据。
    StableCheckpoint capture_checkpoint() const;
    // The caller verifies the loaded graph files and SDK receipt. This checks
    // the complete supplied anchor table and builds a fresh in-process owner.
    // 核对图锚点并重建独立的历史证据实例。
    static std::unique_ptr<StableEvidence> restore_checkpoint(const StableCheckpoint& checkpoint,
                                                               const StableGraphCut& loaded);

    // One owner supplies complete verified graph cuts and prequalified scans.
    // 按预期版本接纳完整图切片。
    bool apply_graph(std::uint64_t expected_revision, const StableGraphCut& graph);
    // 以指定锚点基准处理扫描，按需检查历史截止时间。
    StableFrameResult consume(std::uint64_t expected_revision, const StableBasis& basis,
                              const GeometryScan& scan, const GeometryProfile* profile,
                              std::uint64_t now_steady_ns, bool check_historical_deadline = false);

    // 取得图更新需要匹配的当前版本。
    std::uint64_t revision() const noexcept;
    // 取得最新证据处理进度。
    std::uint64_t evidence_revision() const noexcept;
    // Latest applied watermark that changed persistent content. Runtime-only;
    // the next real checkpoint still carries the latest evidence/cut watermarks.
    // 取得最近一次持久变更的版本。
    std::uint64_t persistent_revision() const noexcept;
    // 获取已提交的栅格视图。
    const RasterCommit& raster() const noexcept;
    // 查看当前稳定支撑及其几何信息。
    const std::map<std::string, StableSupport>& supports() const noexcept;
    // 导出锚点局部空闲掩码。
    std::vector<RasterFreeTile> free_tiles() const;
    // 查询仍被轨迹引用的支撑标识。
    std::vector<std::string> bound_support_ids() const;

private:
    struct State;
    std::unique_ptr<State> state_;
};

}  // namespace minimal_vehicle::native
