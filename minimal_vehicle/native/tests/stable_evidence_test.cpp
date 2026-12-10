#include "stable_evidence.hpp"

#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <sstream>
#include <stdexcept>
#include <string_view>

namespace {

using namespace minimal_vehicle::native;
constexpr std::string_view hex = "0123456789abcdef";

template<class... Fields>
void read(std::istream& input, Fields&... fields) {
    if (!(input >> ... >> fields)) {
        throw std::runtime_error("incomplete stable evidence trace");
    }
}

void emit(std::string_view status, const StableEvidence& evidence,
          const std::shared_ptr<const FixedGrid>& previous) {
    const auto& cut = evidence.raster();
    const auto& grid = *cut.grid;
    const auto& extent = grid.extent;
    const bool changed = cut.grid != previous;
    if (grid.version != (previous ? previous->version : 0) + changed) {
        throw std::runtime_error("grid version differs from immutable identity");
    }
    std::cout << "C " << status << ' ' << evidence.revision() << ' ' << evidence.evidence_revision()
              << ' ' << changed << ' ' << extent.lower.x << ' ' << extent.lower.y << ' '
              << extent.upper.x << ' ' << extent.upper.y << ' ';
    for (const auto pixel : grid.pixels) {
        std::cout << hex[pixel >> 4] << hex[pixel & 15];
    }
    std::cout << "\nT";
    for (const auto cell : cut.dirty_tiles) {
        std::cout << ' ' << cell.x << ' ' << cell.y;
    }
    std::cout << '\n';
    for (const auto& [identity, support] : evidence.supports()) {
        const auto& geometry = support.member.geometry;
        std::cout << "S " << identity << ' ' << support.member.anchor_id << ' ' << support.created_revision
                  << ' ' << support.updated_revision << ' ' << support.first_key.sequence << ' '
                  << support.last_key.sequence << ' ' << geometry.local_cells.size() << ' '
                  << geometry.local_endpoints.size() << "\nL";
        for (const auto cell : geometry.local_cells) {
            std::cout << ' ' << cell.x << ' ' << cell.y;
        }
        std::cout << '\n';
        for (auto point : geometry.local_endpoints) {
            std::cout << "H " << std::scientific << std::setprecision(17) << point.x << ' ' << point.y << '\n';
        }
    }
    for (const auto& tile : evidence.free_tiles()) {
        std::cout << "F " << tile.anchor_id << ' ' << tile.tile_index.x << ' ' << tile.tile_index.y << ' ';
        for (const auto byte : tile.mask) {
            std::cout << hex[byte >> 4] << hex[byte & 15];
        }
        std::cout << '\n';
    }
    std::cout << 'A';
    for (const auto& identity : evidence.bound_support_ids()) {
        std::cout << ' ' << identity;
    }
    std::cout << "\nE\n";
}

std::string_view frame_status(StableFrameStatus status) {
    switch (status) {
    case StableFrameStatus::applied: return "applied";
    case StableFrameStatus::duplicate: return "duplicate";
    case StableFrameStatus::stale_cut: return "stale";
    case StableFrameStatus::capacity: return "limit";
    }
    throw std::runtime_error("unknown frame status");
}

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void check_clear_beams() {
    const RasterExtent extent{{0, 0}, {110, 2}};
    const AnchorPose2D anchor{{0.0, 0.0}, 0.0};
    StableEvidence evidence({0.0, 0.0}, extent);
    require(evidence.apply_graph(evidence.revision(), {1, "map", "digest", {{"a", anchor}}, extent}),
            "could not apply the graph for the clear beam test");
    const StableBasis basis{1, "a", anchor};
    GeometryScan scan{
        {{"boot", "lidar", 1, 1}, 0, 0, "map", {}, {}}, 0, 0, 0, "boot", "laser",
        {{0, BeamKind::clear, {0.025, 0.025}, Point{5.025, 0.025}},
         {1, BeamKind::hit, {0.025, 0.075}, Point{2.025, 0.025}}}};
    for (unsigned i = 0; i < 3; ++i) {
        scan.key.sequence = scan.key.ros_stamp_ns = i + 1;
        scan.sample_steady_ns = i * 500'000'000ULL;
        require(evidence.consume(evidence.revision(), basis, scan, nullptr, scan.sample_steady_ns, false)
                    .status == StableFrameStatus::applied, "clear scan was not accepted");
    }
    const auto& grid = *evidence.raster().grid;
    const auto pixel = [&](std::size_t x) {
        return static_cast<OccupancyValue>(grid.pixels.at(x));
    };
    require(pixel(60) == OccupancyValue::free && pixel(100) == OccupancyValue::free,
            "the 5 m clear ray did not clear its path and endpoint");
    require(pixel(101) == OccupancyValue::unknown, "the ray cleared past 5 m");
    require(pixel(40) == OccupancyValue::unknown, "a measured hit was incorrectly marked free");
}

void require_same_committed(const StableCheckpoint& saved, StableCheckpoint rebuilt) {
    rebuilt.graph = saved.graph;
    rebuilt.cut_revision = saved.cut_revision;
    require(encode_checkpoint(rebuilt) == encode_checkpoint(saved),
            "rebuild changed committed support IDs, geometry, masks or high-water marks");
}

std::unique_ptr<StableEvidence> rebuild(const StableEvidence& original, const char* file) {
    const auto captured = original.capture_checkpoint();
    const auto bytes = encode_checkpoint(captured);
    {
        std::ofstream output(file, std::ios::binary | std::ios::trunc);
        output.exceptions(std::ios::failbit | std::ios::badbit);
        output.write(reinterpret_cast<const char*>(bytes.data()), bytes.size());
        output.close();
    }
    std::ifstream input(file, std::ios::binary);
    require(input.good(), "could not read serialized checkpoint");
    const std::vector<std::uint8_t> saved{std::istreambuf_iterator<char>(input), {}};
    const auto decoded = decode_checkpoint(saved);
    require(encode_checkpoint(decoded) == bytes, "checkpoint codec changed persisted fields");
    auto loaded = decoded.graph;
    loaded.reference_generation = "new-owner";
    loaded.sequence += 10;
    auto bad = loaded;
    bad.anchors.begin()->second.translation.x += 1;
    bool refused = false;
    try {
        StableEvidence::restore_checkpoint(decoded, bad);
    } catch (const std::invalid_argument&) {
        refused = true;
    }
    require(refused, "restore accepted an anchor pose mismatch");
    auto reopened = StableEvidence::restore_checkpoint(decoded, loaded);
    require(reopened->raster().grid->pixels == original.raster().grid->pixels,
            "restored O/F/U pixels differ");
    require(reopened->raster().grid->extent == original.raster().grid->extent,
            "restored lattice extent differs");
    require(reopened->bound_support_ids().empty(), "restored transient track bindings");
    auto retained = reopened->capture_checkpoint();
    require(retained.graph.reference_generation == loaded.reference_generation
                && retained.graph.sequence == loaded.sequence, "restore reused the old live graph token");
    require_same_committed(captured, std::move(retained));
    return reopened;
}

BeamKind beam_kind(std::string_view name) {
    if (name == "hit") return BeamKind::hit;
    if (name == "clear") return BeamKind::clear;
    if (name == "self") return BeamKind::self;
    if (name == "invalid") return BeamKind::invalid;
    throw std::runtime_error("unknown beam kind");
}

std::string_view consume(std::istream& input, StableEvidence& evidence, const GeometryProfile& profile,
                        std::uint64_t& sequence, StableEvidence* resumed) {
    GeometryScan scan;
    StableBasis basis;
    bool use_profile;
    std::uint64_t expected, now;
    std::size_t count;
    auto& k = scan.key;
    read(input, use_profile, expected, basis.graph_sequence, basis.anchor_id, basis.odom_basis.translation.x,
         basis.odom_basis.translation.y, basis.odom_basis.yaw, k.ros_stamp_ns, scan.sample_steady_ns,
         scan.received_steady_ns, scan.valid_until_steady_ns, now, k.sequence, k.source.backend_boot,
         k.source.bridge_boot_id, k.source.capture_generation, k.source.clock_generation,
         k.source_epoch, k.raw_gid, k.bridge_gid, scan.host_boot_id, scan.geometry_id, count);
    scan.beams.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        GeometryBeam beam;
        std::string kind;
        bool endpoint;
        read(input, beam.index, kind, beam.origin_odom.x, beam.origin_odom.y, endpoint);
        beam.kind = beam_kind(kind);
        if (endpoint) {
            auto& p = beam.endpoint_odom.emplace();
            read(input, p.x, p.y);
        }
        scan.beams.push_back(beam);
    }
    sequence = scan.key.sequence;
    const auto status = frame_status(
        evidence.consume(expected, basis, scan, use_profile ? &profile : nullptr, now, true).status);
    if (resumed) {
        const auto previous = resumed->raster().grid;
        basis.graph_sequence += 10;
        require(status == "applied", "unexpected restart-window fixture");
        require(resumed->consume(resumed->revision(), basis, scan, use_profile ? &profile : nullptr, now, true).status
                    == StableFrameStatus::applied, "new owner refused verified scan");
        if (use_profile) {
            require(resumed->supports().empty() && !evidence.supports().empty(),
                    "restart retained an incomplete wall geometry window");
        } else {
            require(previous == resumed->raster().grid && evidence.raster().grid->pixels != previous->pixels,
                    "restart retained an incomplete free confidence window");
        }
    }
    return status;
}

void replay(std::istream& input, bool report, const char* checkpoint = nullptr) {
    GeometryProfile profile{};
    RasterExtent initial{{0, 0}, {}};
    std::unique_ptr<StableEvidence> evidence;
    std::unique_ptr<StableEvidence> resumed;
    std::string scenario;
    unsigned restored_windows = 0, corrected_after_restore = 0;
    bool invalidation_episode = false;
    char tag;
    while (input >> tag) {
        if (tag == 'I') {
            Point origin;
            read(input, scenario, origin.x, origin.y, initial.upper.x, initial.upper.y);
            evidence = std::make_unique<StableEvidence>(origin, initial);
            resumed.reset();
            invalidation_episode = scenario == "unprofiled_free_and_graph_invalidation";
            if (report) std::cout << "I " << scenario << '\n';
        } else if (tag == 'P') {
            read(input, profile.profile_id, profile.evidence_digest, profile.range_sigma_m,
                 profile.odom_translation_error_m, profile.odom_yaw_error_rad, profile.max_scan_distortion_m,
                 profile.cluster_gap_m, profile.cluster_gap_per_m, profile.stable_residual_m,
                 profile.motion_residual_m, profile.min_common_fraction, profile.min_independent_frames,
                 profile.min_span_s, profile.max_gap_s);
        } else if (evidence && tag == 'G') {
            StableGraphCut graph;
            std::size_t count;
            read(input, graph.sequence, graph.reference_generation, graph.anchor_digest, count);
            graph.minimum_extent = initial;
            for (std::size_t i = 0; i < count; ++i) {
                std::string anchor;
                AnchorPose2D pose;
                read(input, anchor, pose.translation.x, pose.translation.y, pose.yaw);
                graph.anchors.emplace(anchor, pose);
            }
            const auto previous = evidence->raster().grid;
            if (!evidence->apply_graph(evidence->revision(), graph)) {
                throw std::runtime_error("graph cut rejected");
            }
            if (checkpoint && invalidation_episode && graph.sequence == 4) {
                require(resumed != nullptr, "missing invalidated cut checkpoint");
                graph.sequence += 10;
                require(resumed->apply_graph(resumed->revision(), graph), "restored graph correction rejected");
                require(resumed->raster().grid->pixels == evidence->raster().grid->pixels,
                        "invalidated free bit revived after restore and correction");
                require_same_committed(evidence->capture_checkpoint(), resumed->capture_checkpoint());
                auto expanded = graph;
                ++expanded.sequence;
                auto extent = resumed->raster().grid->extent;
                --extent.lower.x;
                --extent.lower.y;
                expanded.minimum_extent = extent;
                require(resumed->apply_graph(resumed->revision(), expanded), "negative extent growth rejected");
                require(resumed->raster().grid->extent == extent, "negative extent growth not published");
                rebuild(*resumed, checkpoint);
                ++corrected_after_restore;
                resumed.reset();
            }
            if (checkpoint) {
                auto candidate = rebuild(*evidence, checkpoint);
                if (invalidation_episode && graph.sequence == 3) {
                    resumed = std::move(candidate);
                }
            }
            if (report) emit("graph", *evidence, previous);
        } else if (evidence && tag == 'Q') {
            const auto previous = evidence->raster().grid;
            std::uint64_t sequence;
            const auto status = consume(input, *evidence, profile, sequence, resumed.get());
            if (resumed) {
                ++restored_windows;
                resumed.reset();
            }
            if (checkpoint && status == "applied") {
                auto candidate = rebuild(*evidence, checkpoint);
                if ((invalidation_episode && sequence == 14)
                    || (scenario == "stable_occluded_motion_and_partial_removal" && sequence == 3)) {
                    resumed = std::move(candidate);
                }
            }
            if (report) emit(status, *evidence, previous);
        } else {
            throw std::runtime_error("unknown stable evidence trace tag");
        }
    }
    if (checkpoint) {
        require(restored_windows == 2 && corrected_after_restore == 1,
                "checkpoint replay did not exercise all restart branches");
    }
}

}  // namespace

int main(int argc, char** argv) {
    try {
        check_clear_beams();
        const bool checkpoint = argc == 4 && std::string_view(argv[2]) == "--checkpoint";
        if (argc != 2 && argc != 3 && !checkpoint) {
            throw std::runtime_error("usage: stable_evidence_test TRACE [QUIET_REPEATS | --checkpoint FILE]");
        }
        std::ifstream input(argv[1]);
        if (!input) {
            throw std::runtime_error("could not open stable evidence trace");
        }
        std::ios::sync_with_stdio(false);
        if (argc == 2 || checkpoint) {
            replay(input, true, checkpoint ? argv[3] : nullptr);
        } else {
            std::ostringstream bytes;
            bytes << input.rdbuf();
            const auto trace = bytes.str();
            const auto count = std::stoul(argv[2]);
            for (std::size_t i = 0; i < count; ++i) {
                std::istringstream copy(trace);
                replay(copy, false);
            }
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
