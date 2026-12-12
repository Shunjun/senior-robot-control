#include "cell_evidence.hpp"
#include "n10plus_geometry_profile.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <fstream>

using namespace minimal_vehicle::native;

int main(int argc,char** argv) {
    std::ofstream transcript;
    if(argc==2) {
        transcript.open(argv[1],std::ios::binary);
        if(!transcript)throw std::runtime_error("frame transcript open failed");
    }
    const auto record=[&](const std::vector<std::uint8_t>& bytes) {
        if(!transcript.is_open())return;
        const auto size=static_cast<std::uint64_t>(bytes.size());
        for(unsigned shift=0;shift<64;shift+=8)transcript.put(static_cast<char>(size>>shift));
        transcript.write(reinterpret_cast<const char*>(bytes.data()),bytes.size());
        if(!transcript)throw std::runtime_error("frame transcript write failed");
    };
    CellEvidence owner({0, 0}, {{-180, -180}, {180, 180}});
    StableGraphCut graph{1, "map", std::string(64, 'a'), {{"a", {{0, 0}, 0}}}, {}};
    if (!owner.apply_graph(0, graph)) return 1;
    std::vector<double> elapsed;
    std::uint64_t digest = 14695981039346656037ull;
    const auto hash = [&](const auto& bytes) {
        for (auto byte : bytes) digest = (digest ^ byte) * 1099511628211ull;
    };
    CellFrameTiming sums;
    std::shared_ptr<const FixedGrid> frozen;
    std::vector<std::uint8_t> frozen_pixels;
    for (unsigned frame = 0; frame < 240; ++frame) {
        const auto stamp = (frame + 1) * 100'000'000ULL;
        GeometryScan scan{{{"boot", "laser", 1, 1}, frame + 1, stamp, "epoch", {}, {}},
                          stamp, stamp, 0, "boot", "laser", {}};
        // Deterministic full angular input. Explicit clears model only trusted
        // no-return observations; they are never synthesized from missing bins.
        for (unsigned beam = 0; beam < 720; ++beam) {
            const double angle = beam * 2 * std::acos(-1.) / 720;
            const double range = 4 + .006 * std::sin(beam * 1.37 + frame * 1.73);
            scan.beams.push_back({beam, beam % 3 ? BeamKind::clear : BeamKind::hit,
                                  {0, 0}, Point{range * std::cos(angle), range * std::sin(angle)}});
        }
        const auto start = std::chrono::steady_clock::now();
        CellFrameTiming timing;
        const auto result = owner.consume(owner.revision(), {1, "a", {{0, 0}, 0}}, scan,
                                           &n10plus_geometry_profile, stamp, false, &timing);
        sums.copy_ms += timing.copy_ms;
        sums.tracking_ms += timing.tracking_ms;
        sums.rays_ms += timing.rays_ms;
        sums.free_ms += timing.free_ms;
        sums.candidates_ms += timing.candidates_ms;
        sums.commit_ms += timing.commit_ms;
        sums.raster_ms += timing.raster_ms;
        sums.state_ms += timing.state_ms;
        sums.free_trace_ms+=timing.free_trace_ms;sums.free_aggregate_ms+=timing.free_aggregate_ms;
        sums.free_prior_ms+=timing.free_prior_ms;sums.free_stage_ms+=timing.free_stage_ms;
        sums.free_write_ms+=timing.free_write_ms;
        sums.crossing_ms += timing.crossing_ms;
        sums.protected_cells += timing.protected_cells;
        sums.protected_unique += timing.protected_unique;
        sums.transient_cells += timing.transient_cells;
        sums.transient_unique += timing.transient_unique;
        elapsed.push_back(std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - start).count());
        if (result.status != StableFrameStatus::applied) throw std::runtime_error("frame rejected");
        const auto persistent=owner.persistent_pixels();
        hash(persistent);
        hash(owner.display_grid()->pixels);
        record(persistent);record(owner.display_grid()->pixels);
        if(transcript.is_open() && (frame==0 || frame==2 || frame==20 || frame==239)) {
            const CellRuntimeBinding binding{"map",1,frame+1,std::string(64,'b'),"boot"};
            record(owner.capture_runtime().encode(binding,32*1024*1024));
        }
        if (frame == 20) { frozen = owner.display_grid(); frozen_pixels = frozen->pixels; }
        if (frozen && frozen->pixels != frozen_pixels) throw std::runtime_error("snapshot mutated");
    }
    const auto checkpoint=encode_checkpoint(owner.capture_checkpoint());
    hash(checkpoint);record(checkpoint);
    double total = 0;
    for (double value : elapsed) total += value;
    std::sort(elapsed.begin(), elapsed.end());
    std::cout << "frames=240 beams=172800 digest=" << digest << " mean_ms=" << total / elapsed.size()
              << " p95_ms=" << elapsed[227] << '\n';
    std::cout << "mean stages ms: copy=" << sums.copy_ms / 240 << " tracking=" << sums.tracking_ms / 240
              << " rays=" << sums.rays_ms / 240 << " free=" << sums.free_ms / 240
              << " crossing=" << sums.crossing_ms / 240 << " candidates=" << sums.candidates_ms / 240
              << " commit=" << sums.commit_ms / 240 << '\n';
    std::cout<<"detail ms: free_trace="<<sums.free_trace_ms/240<<" free_aggregate="<<sums.free_aggregate_ms/240
             <<" free_prior="<<sums.free_prior_ms/240<<" free_stage="<<sums.free_stage_ms/240
             <<" free_write="<<sums.free_write_ms/240<<" raster="<<sums.raster_ms/240<<" state="<<sums.state_ms/240<<'\n';
    std::cout << "protection totals: local_raw="<<sums.protected_cells<<" local_unique="<<sums.protected_unique
              <<" world_raw="<<sums.transient_cells<<" world_unique="<<sums.transient_unique<<'\n';
}
