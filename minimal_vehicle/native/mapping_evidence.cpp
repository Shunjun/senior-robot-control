#include "cell_evidence.hpp"

#include <type_traits>
#include <stdexcept>

namespace minimal_vehicle::native {
MappingEvidence::MappingEvidence()
    : owner_(std::make_unique<CellEvidence>(Point{0, 0}, RasterExtent{{0, 0}, {1, 1}}, .03)) {}

std::unique_ptr<MappingEvidence> MappingEvidence::historical_empty() {
    //Compatible: SDK stock restores must not create or relabel 3cm evidence.
    return std::unique_ptr<MappingEvidence>(new MappingEvidence(
        std::make_unique<StableEvidence>(Point{0, 0}, RasterExtent{{0, 0}, {1, 1}})));
}
std::unique_ptr<MappingEvidence> MappingEvidence::restore_checkpoint(const StableCheckpoint& cp, const StableGraphCut& loaded) {
    if (!cp.cell_layout()) throw std::invalid_argument("unsupported fixed checkpoint version");
    return std::unique_ptr<MappingEvidence>(new MappingEvidence(CellEvidence::restore_checkpoint(cp, loaded)));
}
void MappingEvidence::interrupt_confirmation() {
    std::get<std::unique_ptr<CellEvidence>>(owner_)->interrupt_confirmation();
}

void MappingEvidence::begin_epoch() {
    std::get<std::unique_ptr<CellEvidence>>(owner_)->begin_epoch();
}
CellRuntimeCut MappingEvidence::capture_runtime() const {
    if(!cell_mode()) throw std::logic_error("runtime cut requires five-state owner");
    return std::get<std::unique_ptr<CellEvidence>>(owner_)->capture_runtime();
}
std::unique_ptr<MappingEvidence> MappingEvidence::restore_checkpoint(const StableCheckpoint& cp,const StableGraphCut& graph,
    const std::vector<std::uint8_t>& bytes,const CellRuntimeBinding& binding,std::size_t budget) {
    if (!cp.cell_layout()) throw std::invalid_argument("runtime restore requires a cell checkpoint");
    return std::unique_ptr<MappingEvidence>(new MappingEvidence(CellEvidence::restore_checkpoint(cp,graph,bytes,binding,budget)));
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
std::optional<std::vector<std::uint8_t>> MappingEvidence::depth_pixels() const {
    if (const auto cell=std::get_if<std::unique_ptr<CellEvidence>>(&owner_)) return (*cell)->depth_pixels();
    return {};
}
StableCheckpoint MappingEvidence::capture_checkpoint() const {
    return std::visit([](const auto& p) { return p->capture_checkpoint(); }, owner_);
}
bool MappingEvidence::apply_graph(std::uint64_t expected, const StableGraphCut& graph) {
    return std::visit([&](const auto& p) { return p->apply_graph(expected, graph); }, owner_);
}
StableFrameResult MappingEvidence::consume(std::uint64_t expected, const StableBasis& basis, const GeometryScan& scan,
                                         const GeometryProfile* profile, std::uint64_t now, bool historical_deadline) {
    //Compatible A historical 5 cm owner can receive fresh online scans too.
    if (!cell_mode() && scan.association != GeometryAssociation::shape_only) {
        auto legacy = scan;
        legacy.association = GeometryAssociation::shape_only;
        return std::get<std::unique_ptr<StableEvidence>>(owner_)->consume(
            expected, basis, legacy, profile, now, historical_deadline);
    }
    return std::visit([&](const auto& p) { return p->consume(expected, basis, scan, profile, now, historical_deadline); }, owner_);
}
}  // namespace minimal_vehicle::native
