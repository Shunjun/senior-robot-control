#pragma once

#include "fixed_projection.hpp"

#include <map>
#include <memory>

namespace minimal_vehicle::native {

struct RasterExtent {
    Cell lower;
    Cell upper;  // Exclusive, in persistent lattice coordinates.

    // 比较两个栅格范围的上下界是否一致。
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
    // Current-cut world lattice cells, not retained historical ray sources.
    std::vector<Cell> inferred_invalidations{};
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
    bool content_changed = false;  // Admitted members/poses/extent, independent of pixels.
};

struct RasterCellEvidence {
    bool measured = false;
    bool inferred = false;
    bool stable = false;
};

class FixedRaster {
public:
    enum class Mode { legacy_rays, cells };
    //Compatible: historical callers retain source-qualified masks/invalidation.
    // 按指定模式创建固定晶格与初始覆盖范围。
    FixedRaster(double resolution, Point lattice_origin, RasterExtent initial_extent,
                Mode mode = Mode::legacy_rays);
    // 销毁栅格内部索引及所有成员。
    ~FixedRaster();

    // Single owner. A stale batch returns false; validation or capacity errors
    // throw. On either failure the last published cut and masks are untouched.
    // 仅在预期修订匹配时提交整批修改。
    bool commit(const RasterBatch& batch);
    // 返回当前提交的只读引用。
    const RasterCommit& current() const noexcept;
    // 查找指定来源在局部瓦片上的空闲掩码。
    std::optional<FreeMask> free_mask(const std::string& anchor_id, Cell tile_index,
                                    FreeLayer layer = FreeLayer::legacy, const std::string& source = {}) const;
    // 导出合并后的锚点空闲瓦片。
    std::vector<RasterFreeTile> free_tiles() const;
    // 导出保留来源和证据层的空闲瓦片。
    std::vector<RasterFreeTile> classified_free_tiles() const;
    // 枚举仍贡献推断空闲的射线。
    std::vector<InferredRay> inferred_rays() const;
    // 查询一个目标格的各类证据。
    RasterCellEvidence cell_evidence(Cell cell) const noexcept;
    // Private five-state rendering basis: U=0,M=1,I=2,S=4; no candidates.
    // 按持久证据分类生成像素数组。
    std::vector<std::uint8_t> classified_pixels() const;
    // 在给定范围和预算内查询邻近支撑。
    std::optional<std::vector<std::string>> nearby_supports(RasterExtent bounds,
                                                           std::size_t limit = 8) const;

private:
    friend class StableEvidence;
    // Fresh live inference is optional at source capacity. Strict commit and
    // checkpoint restoration never use this admission policy.
    // 允许实时帧延后新增推断来源。
    bool commit_live(const RasterBatch& batch);
    // 共用暂存和发布流程，按参数决定是否推迟新增来源。
    bool commit_impl(const RasterBatch& batch, bool defer_new_inferred);
    struct State;
    std::unique_ptr<State> state_;
};

}  // namespace minimal_vehicle::native
