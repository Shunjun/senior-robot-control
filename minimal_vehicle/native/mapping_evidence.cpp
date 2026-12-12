#include "cell_evidence.hpp"

#include <type_traits>
#include <stdexcept>

namespace minimal_vehicle::native {
// 从原点处的单格范围创建三厘米单元证据。
MappingEvidence::MappingEvidence()
    : owner_(std::make_unique<CellEvidence>(Point{0, 0}, RasterExtent{{0, 0}, {1, 1}}, .03)) {}

// 为历史 SDK 图建立旧版空栅格，保留原有分辨率语义。
std::unique_ptr<MappingEvidence> MappingEvidence::historical_empty() {
    //Compatible: SDK stock restores must not create or relabel 3cm evidence.
    return std::unique_ptr<MappingEvidence>(new MappingEvidence(
        std::make_unique<StableEvidence>(Point{0, 0}, RasterExtent{{0, 0}, {1, 1}})));
}
// 第三版使用单元恢复流程，其余版本交给历史证据实现。
std::unique_ptr<MappingEvidence> MappingEvidence::restore_checkpoint(const StableCheckpoint& cp, const StableGraphCut& loaded) {
    if (cp.format_version == 3)
        return std::unique_ptr<MappingEvidence>(new MappingEvidence(CellEvidence::restore_checkpoint(cp, loaded)));
    return std::unique_ptr<MappingEvidence>(new MappingEvidence(StableEvidence::restore_checkpoint(cp, loaded)));
}
// 只允许五态单元后端冻结运行时状态。
CellRuntimeCut MappingEvidence::capture_runtime() const {
    if(!cell_mode()) throw std::logic_error("runtime cut requires five-state owner");
    return std::get<std::unique_ptr<CellEvidence>>(owner_)->capture_runtime();
}
// 拒绝非第三版格式，带绑定信息和大小预算恢复单元后端。
std::unique_ptr<MappingEvidence> MappingEvidence::restore_checkpoint(const StableCheckpoint& cp,const StableGraphCut& graph,
    const std::vector<std::uint8_t>& bytes,const CellRuntimeBinding& binding,std::size_t budget) {
    if(cp.format_version!=3) throw std::invalid_argument("runtime restore requires v3");
    return std::unique_ptr<MappingEvidence>(new MappingEvidence(CellEvidence::restore_checkpoint(cp,graph,bytes,binding,budget)));
}
// 检查变体中实际持有的证据类型。
bool MappingEvidence::cell_mode() const noexcept { return std::holds_alternative<std::unique_ptr<CellEvidence>>(owner_); }
// 单元模式返回三厘米，历史模式返回原空闲格边长。
double MappingEvidence::resolution() const noexcept { return cell_mode() ? .03 : free_cell_size_m; }
// 访问实际后端并读取栅格修订号。
std::uint64_t MappingEvidence::revision() const { return std::visit([](const auto& p) { return p->revision(); }, owner_); }
// 访问实际后端并读取证据进度。
std::uint64_t MappingEvidence::evidence_revision() const { return std::visit([](const auto& p) { return p->evidence_revision(); }, owner_); }
// 访问实际后端并读取最近持久变更版本。
std::uint64_t MappingEvidence::persistent_revision() const { return std::visit([](const auto& p) { return p->persistent_revision(); }, owner_); }
// 按引用返回当前后端的栅格提交。
const RasterCommit& MappingEvidence::raster() const {
    // 从变体持有的实例借用提交，避免复制网格。
    return std::visit([](const auto& p) -> const RasterCommit& { return p->raster(); }, owner_);
}
// 单元地图使用含候选的显示层，历史地图直接使用提交网格。
const std::shared_ptr<const FixedGrid>& MappingEvidence::preview_grid() const {
    if (const auto cell = std::get_if<std::unique_ptr<CellEvidence>>(&owner_)) return (*cell)->display_grid();
    return std::get<std::unique_ptr<StableEvidence>>(owner_)->raster().grid;
}
// 单元地图导出持久分类，历史地图直接复制栅格像素。
std::vector<std::uint8_t> MappingEvidence::persistent_pixels() const {
    if (const auto cell = std::get_if<std::unique_ptr<CellEvidence>>(&owner_)) return (*cell)->persistent_pixels();
    return std::get<std::unique_ptr<StableEvidence>>(owner_)->raster().grid->pixels;
}
// 按当前证据类型生成检查点。
StableCheckpoint MappingEvidence::capture_checkpoint() const {
    // 调用所持实例的冻结实现。
    return std::visit([](const auto& p) { return p->capture_checkpoint(); }, owner_);
}
// 按预期版本分派图更新。
bool MappingEvidence::apply_graph(std::uint64_t expected, const StableGraphCut& graph) {
    // 向具体后端传递图切片和并发版本条件。
    return std::visit([&](const auto& p) { return p->apply_graph(expected, graph); }, owner_);
}
// 按当前地图类型分派扫描处理。
StableFrameResult MappingEvidence::consume(std::uint64_t expected, const StableBasis& basis, const GeometryScan& scan,
                                         const GeometryProfile* profile, std::uint64_t now, bool historical_deadline) {
    // 向具体证据实现传递帧基准、配置及截止时间检查选项。
    return std::visit([&](const auto& p) { return p->consume(expected, basis, scan, profile, now, historical_deadline); }, owner_);
}
}  // namespace minimal_vehicle::native
