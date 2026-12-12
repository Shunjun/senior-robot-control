#pragma once

#include "stable_evidence.hpp"
#include <variant>

namespace minimal_vehicle::native {

enum class CellClass { unknown = 0, measured_free = 1, inferred_free = 2, candidate_obstacle = 3, stable_obstacle = 4 };

// 将网格几何、图序号和分类像素编码为单元显示帧。
std::vector<std::uint8_t> encode_cell_display(const FixedGrid& grid, double resolution, std::uint64_t graph_sequence);

// Core-only classifications. These are evidence bits, never ROS occupancy values.
struct CellEvidenceBits {
    bool measured = false;
    bool inferred = false;
    bool candidate = false;
    bool stable = false;

    // 按稳定障碍、候选和空闲证据的优先级确定显示类别。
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
    // 读写绑定运行时文件的地图代次、水位和证据身份。
    template<class A> void runtime_fields(A& a) { a(map_id,content_generation,watermark,fixed_sha256,evidence_epoch); }
};
class CellRuntimeCut {
public:
    // 将冻结状态与指定检查点绑定并限制编码总字节数。
    std::vector<std::uint8_t> encode(const CellRuntimeBinding&, std::size_t max_bytes) const;
private:
    struct Data;
    std::shared_ptr<const Data> data_;
    // 接管只读快照的共享所有权。
    explicit CellRuntimeCut(std::shared_ptr<const Data> data) : data_(std::move(data)) {}
    friend class CellEvidence;
};

// New-map owner; historical 5cm checkpoints remain owned by StableEvidence.
class CellEvidence {
public:
    // 为指定晶格原点、初始范围和分辨率建立单元地图。
    CellEvidence(Point lattice_origin, RasterExtent initial_extent, double resolution_m = .03);
    // 随对象一起释放内部证据状态。
    ~CellEvidence();

    // 在预期修订仍有效时应用新图及锚点位姿。
    bool apply_graph(std::uint64_t expected_revision, const StableGraphCut& graph);
    // 按图基准处理扫描并报告几何和栅格更新结果。
    StableFrameResult consume(std::uint64_t expected_revision, const StableBasis& basis,
                              const GeometryScan& scan, const GeometryProfile* profile,
                              std::uint64_t now_steady_ns, bool check_historical_deadline = false);

    // 查询世界单元上并存的空闲、候选和稳定证据。
    CellEvidenceBits cell(Cell world_lattice_cell) const noexcept;
    // 提供最近一次栅格提交的只读视图。
    const RasterCommit& raster() const noexcept;
    // 按证据层导出空闲掩码。
    std::vector<RasterFreeTile> free_tiles() const;
    // 查询下一次更新应匹配的栅格版本。
    std::uint64_t revision() const noexcept;
    // 查询最近持久变更的版本。
    std::uint64_t persistent_revision() const noexcept;
    // 查询当前证据版本。
    std::uint64_t evidence_revision() const noexcept;
    // 获取含临时候选的显示缓存。
    const std::shared_ptr<const FixedGrid>& display_grid() const;
    // 获取可随检查点保存的分类像素。
    std::vector<std::uint8_t> persistent_pixels() const;
    // 冻结可持久化的图与单元证据。
    StableCheckpoint capture_checkpoint() const;
    // 另存继续跟踪所需的瞬时状态。
    CellRuntimeCut capture_runtime() const;
    // 结合绑定证明和预算恢复固定证据与运行时状态。
    static std::unique_ptr<CellEvidence> restore_checkpoint(const StableCheckpoint&, const StableGraphCut&,
        const std::vector<std::uint8_t>& runtime, const CellRuntimeBinding&, std::size_t max_bytes);
    // 依据已加载图重建固定单元证据。
    static std::unique_ptr<CellEvidence> restore_checkpoint(const StableCheckpoint&, const StableGraphCut& loaded);

private:
    struct State;
    std::unique_ptr<State> state_;
};

// Dispatch only: exactly one evidence owner, no extra store or checkpoint authority.
class MappingEvidence {
public:
    // 默认创建三厘米单元地图。
    MappingEvidence();
    // 为历史图建立空的旧分辨率证据容器。
    static std::unique_ptr<MappingEvidence> historical_empty();
    // 按检查点格式选择对应的恢复实现。
    static std::unique_ptr<MappingEvidence> restore_checkpoint(const StableCheckpoint&, const StableGraphCut&);
    // 判断当前是否使用五态单元证据。
    bool cell_mode() const noexcept;
    // 返回当前证据后端的米制单元边长。
    double resolution() const noexcept;
    // 读取后端栅格修订号。
    std::uint64_t revision() const;
    // 读取后端证据修订号。
    std::uint64_t evidence_revision() const;
    // 读取后端持久内容修订号。
    std::uint64_t persistent_revision() const;
    // 借用所选后端的当前提交。
    const RasterCommit& raster() const;
    // 获取适合当前后端的预览网格。
    const std::shared_ptr<const FixedGrid>& preview_grid() const;
    // 提取当前后端可持久化的像素。
    std::vector<std::uint8_t> persistent_pixels() const;
    // 按当前后端格式冻结检查点。
    StableCheckpoint capture_checkpoint() const;
    // 为单元后端冻结续接状态。
    CellRuntimeCut capture_runtime() const;
    // 用第三版检查点及匹配运行时恢复建图后端。
    static std::unique_ptr<MappingEvidence> restore_checkpoint(const StableCheckpoint&, const StableGraphCut&,
        const std::vector<std::uint8_t>&, const CellRuntimeBinding&, std::size_t max_bytes);
    // 把带版本条件的图更新交给所选后端。
    bool apply_graph(std::uint64_t, const StableGraphCut&);
    // 向当前后端提交扫描及其时间和几何约束。
    StableFrameResult consume(std::uint64_t, const StableBasis&, const GeometryScan&, const GeometryProfile*,
                              std::uint64_t now, bool historical_deadline = false);
private:
    using Owner = std::variant<std::unique_ptr<CellEvidence>, std::unique_ptr<StableEvidence>>;
    // 接管传入的单元或历史证据实例。
    explicit MappingEvidence(Owner owner) : owner_(std::move(owner)) {}
    Owner owner_;
};

}  // namespace minimal_vehicle::native
