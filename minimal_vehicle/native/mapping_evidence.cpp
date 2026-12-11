#include "cell_evidence.hpp"

#include <type_traits>

namespace minimal_vehicle::native {
MappingEvidence::MappingEvidence()
    : owner_(std::make_unique<CellEvidence>(Point{0, 0}, RasterExtent{{0, 0}, {1, 1}}, .03)) {}

std::unique_ptr<MappingEvidence> MappingEvidence::historical_empty() {
    //Compatible: SDK stock restores must not create or relabel 3cm evidence.
    return std::unique_ptr<MappingEvidence>(new MappingEvidence(
        std::make_unique<StableEvidence>(Point{0, 0}, RasterExtent{{0, 0}, {1, 1}})));
}
std::unique_ptr<MappingEvidence> MappingEvidence::restore_checkpoint(const StableCheckpoint& cp, const StableGraphCut& loaded) {
    if (cp.format_version == 3)
        return std::unique_ptr<MappingEvidence>(new MappingEvidence(CellEvidence::restore_checkpoint(cp, loaded)));
    return std::unique_ptr<MappingEvidence>(new MappingEvidence(StableEvidence::restore_checkpoint(cp, loaded)));
}
bool MappingEvidence::cell_mode() const noexcept { return std::holds_alternative<std::unique_ptr<CellEvidence>>(owner_); }
double MappingEvidence::resolution() const noexcept { return cell_mode() ? .03 : free_cell_size_m; }
std::uint64_t MappingEvidence::revision() const { return std::visit([](const auto& p) { return p->revision(); }, owner_); }
std::uint64_t MappingEvidence::evidence_revision() const { return std::visit([](const auto& p) { return p->evidence_revision(); }, owner_); }
std::uint64_t MappingEvidence::persistent_revision() const { return std::visit([](const auto& p) { return p->persistent_revision(); }, owner_); }
const RasterCommit& MappingEvidence::raster() const {
    return std::visit([](const auto& p) -> const RasterCommit& { return p->raster(); }, owner_);
}
const std::shared_ptr<const FixedGrid>& MappingEvidence::preview_grid() const {
    if (const auto cell = std::get_if<std::unique_ptr<CellEvidence>>(&owner_)) return (*cell)->display_grid();
    return std::get<std::unique_ptr<StableEvidence>>(owner_)->raster().grid;
}
std::vector<std::uint8_t> MappingEvidence::persistent_pixels() const {
    if (const auto cell = std::get_if<std::unique_ptr<CellEvidence>>(&owner_)) return (*cell)->persistent_pixels();
    return std::get<std::unique_ptr<StableEvidence>>(owner_)->raster().grid->pixels;
}
StableCheckpoint MappingEvidence::capture_checkpoint() const {
    return std::visit([](const auto& p) { return p->capture_checkpoint(); }, owner_);
}
bool MappingEvidence::apply_graph(std::uint64_t expected, const StableGraphCut& graph) {
    return std::visit([&](const auto& p) { return p->apply_graph(expected, graph); }, owner_);
}
StableFrameResult MappingEvidence::consume(std::uint64_t expected, const StableBasis& basis, const GeometryScan& scan,
                                         const GeometryProfile* profile, std::uint64_t now, bool historical_deadline) {
    return std::visit([&](const auto& p) { return p->consume(expected, basis, scan, profile, now, historical_deadline); }, owner_);
}
}  // namespace minimal_vehicle::native
