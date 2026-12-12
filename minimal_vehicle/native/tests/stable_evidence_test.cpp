#include "stable_evidence.hpp"
#include "n10plus_geometry_profile.hpp"

#include <fstream>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <sstream>
#include <stdexcept>
#include <string_view>

namespace {

using namespace minimal_vehicle::native;
constexpr std::string_view hex = "0123456789abcdef";
std::vector<std::int64_t> frame_durations;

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
    if (const auto* path = std::getenv("MV_SOURCE_CUTS")) {
        const auto source = evidence.capture_checkpoint();
        const auto bytes = encode_checkpoint(source);
        static std::ofstream cuts(path, std::ios::binary | std::ios::trunc);
        const auto size = static_cast<std::uint64_t>(bytes.size());
        cuts.write(reinterpret_cast<const char*>(&size), sizeof(size));
        cuts.write(reinterpret_cast<const char*>(bytes.data()), bytes.size());
        if (!cuts) throw std::runtime_error("could not write source cut comparison");
        if (std::getenv("MV_RESTORE_EACH_CUT")) {
            const auto restored = StableEvidence::restore_checkpoint(decode_checkpoint(bytes), source.graph);
            auto rebuilt = restored->capture_checkpoint();
            rebuilt.cut_revision = source.cut_revision;
            if (encode_checkpoint(rebuilt) != bytes) throw std::runtime_error("source cut changed on restoration");
        }
    }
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

void check_long_wall_and_moving_target() {
    const AnchorPose2D anchor{{0, 0}, 0};
    StableEvidence wall({0, 0}, {{0, 0}, {1, 1}});
    StableEvidence moving({0, 0}, {{0, 0}, {1, 1}});
    for (auto* evidence : {&wall, &moving}) {
        require(evidence->apply_graph(evidence->revision(), {1, "map", "digest", {{"a", anchor}}, {}}),
                "could not apply long wall graph");
    }
    const StableBasis basis{1, "a", anchor};
    std::string wall_id;
    for (unsigned i = 0; i < 9; ++i) {
        const auto stamp = 1'000'000'000ULL + i * 100'000'000ULL;
        GeometryScan scan{
            {{"boot", "lidar", 1, 1}, i + 1, stamp, "map", {}, {}},
            stamp, stamp, 0, "boot", "laser", {}};
        for (unsigned index = 0; index < 68; ++index) {
            scan.beams.push_back({index, BeamKind::hit, {0, 0}, Point{4, 0.045 * index}});
        }
        require(wall.consume(wall.revision(), basis, scan, &n10plus_geometry_profile, stamp, false).status
                    == StableFrameStatus::applied, "long wall frame rejected");
        require(wall.supports().size() == (i >= 5 ? 1u : 0u), "long static wall did not commit");
        if (i == 5) wall_id = wall.supports().begin()->first;
        if (i >= 5) {
            require(wall.supports().begin()->first == wall_id, "long wall support was duplicated");
            const auto& grid = *wall.raster().grid;
            const auto width = grid.extent.upper.x - grid.extent.lower.x;
            require(grid.pixels.at((30 - grid.extent.lower.y) * width + 80 - grid.extent.lower.x)
                        == static_cast<std::uint8_t>(OccupancyValue::occupied),
                    "long wall support was not rendered occupied");
        }
        for (auto& beam : scan.beams) beam.endpoint_odom->x += 0.12 * i;
        require(moving.consume(moving.revision(), basis, scan, &n10plus_geometry_profile, stamp, false).status
                    == StableFrameStatus::applied, "moving target frame rejected");
        require(moving.supports().empty(), "original moving sample became a fixed wall");
    }
    // A fresh tracker must find and reuse the existing wall through the index.
    require(wall.apply_graph(wall.revision(), {2, "new-map", "digest", {{"a", anchor}}, {}}),
            "could not reset wall tracking reference");
    for (unsigned i = 0; i < 6; ++i) {
        const auto stamp = 2'000'000'000ULL + i * 100'000'000ULL;
        GeometryScan scan{
            {{"boot", "lidar", 1, 1}, i + 10, stamp, "new-map", {}, {}},
            stamp, stamp, 0, "boot", "laser", {}};
        for (unsigned index = 0; index < 68; ++index) {
            scan.beams.push_back({index, BeamKind::hit, {0, 0}, Point{4, 0.045 * index}});
        }
        require(wall.consume(wall.revision(), {2, "a", anchor}, scan, &n10plus_geometry_profile, stamp, false)
                    .status == StableFrameStatus::applied, "wall reacquisition frame rejected");
    }
    require(wall.supports().size() == 1 && wall.supports().begin()->first == wall_id
                && wall.bound_support_ids() == std::vector<std::string>{wall_id},
            "reacquired long wall did not reuse its support");
    const auto wall_cells = wall.supports().begin()->second.member.geometry.local_cells.size();
    for (unsigned i = 0; i < 3; ++i) {
        const auto stamp = 3'000'000'000ULL + i * 100'000'000ULL;
        GeometryScan clear{{{"boot", "lidar", 1, 1}, i + 20, stamp, "new-map", {}, {}},
            stamp, stamp, 0, "boot", "laser", {{0, BeamKind::clear, {.025, 1.525}, Point{5.025, 1.525}}}};
        require(wall.consume(wall.revision(), {2, "a", anchor}, clear, nullptr, stamp).status
                    == StableFrameStatus::applied, "inferred wall crossing rejected");
    }
    require(wall.supports().at(wall_id).member.geometry.local_cells.size() == wall_cells,
            "inferred free irreversibly deleted stable wall geometry");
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

void check_inferred_tail_revocation() {
    const AnchorPose2D anchor{{0, 0}, 0};
    StableEvidence evidence({0, 0}, {{0, 0}, {110, 4}});
    require(evidence.apply_graph(0, {1, "map", std::string(64, 'a'), {{"a", anchor}}, {}}), "tail graph");
    GeometryScan scan{{{"boot", "lidar", 1, 1}, 0, 0, "map", {}, {}}, 0, 0, 0, "boot", "laser", {}};
    const auto send = [&](BeamKind kind, Point origin, Point endpoint) {
        ++scan.key.sequence;
        scan.key.ros_stamp_ns = scan.sample_steady_ns = scan.received_steady_ns = scan.key.sequence * 100'000'000;
        scan.beams = {{0, kind, origin, endpoint}};
        require(evidence.consume(evidence.revision(), {1, "a", anchor}, scan, nullptr, scan.sample_steady_ns).status
                    == StableFrameStatus::applied, "tail scan rejected");
    };
    const auto pixel = [&](int x) {
        const auto& grid = *evidence.raster().grid;
        return grid.pixels.at((0 - grid.extent.lower.y) * (grid.extent.upper.x - grid.extent.lower.x)
                             + x - grid.extent.lower.x);
    };
    for (int i = 0; i < 3; ++i) send(BeamKind::clear, {.025, .025}, {5.025, .025});
    require(pixel(20) == 0 && pixel(80) == 0, "third inferred frame did not clear");
    send(BeamKind::hit, {.025, .025}, {2.025, .025});
    require(pixel(20) == 0, "hit removed the inferred front");
    require(pixel(80) == 255, "new hit left its inferred tail free");
    for (int i = 0; i < 3; ++i) send(BeamKind::clear, {.025, .075}, {5.025, .075});
    require(pixel(80) == 255, "unrelated clear revived a revoked tail");
}

struct FreeEpisode {
    AnchorPose2D anchor{{0, 0}, 0};
    StableGraphCut graph{1, "map", std::string(64, 'a'), {{"a", anchor}}, {}};
    std::unique_ptr<StableEvidence> evidence = std::make_unique<StableEvidence>(Point{0, 0}, RasterExtent{{-40, -40}, {160, 160}});
    GeometryScan scan{{{"boot", "lidar", 1, 1}, 0, 0, "map", {}, {}}, 0, 0, 0, "boot", "laser", {}};

    FreeEpisode() { require(evidence->apply_graph(0, graph), "free episode graph"); }
    StableFrameStatus send(std::vector<GeometryBeam> beams) {
        ++scan.key.sequence;
        scan.key.ros_stamp_ns = scan.sample_steady_ns = scan.received_steady_ns = scan.key.sequence * 500'000'000;
        scan.beams = std::move(beams);
        return evidence->consume(evidence->revision(), {graph.sequence, "a", anchor}, scan, nullptr, scan.sample_steady_ns).status;
    }
    int pixel(int x, int y = 0) const {
        const auto& grid = *evidence->raster().grid;
        return grid.pixels.at((y - grid.extent.lower.y) * (grid.extent.upper.x - grid.extent.lower.x)
                             + x - grid.extent.lower.x);
    }
    void restart() {
        const auto saved = decode_checkpoint(encode_checkpoint(evidence->capture_checkpoint()));
        graph.reference_generation += "-restart";
        ++graph.sequence;
        evidence = StableEvidence::restore_checkpoint(saved, graph);
    }
};

void check_free_provenance_lifecycle() {
    const GeometryBeam clear{0, BeamKind::clear, {.025, .025}, Point{5.025, .025}};
    const GeometryBeam hit{0, BeamKind::hit, {.025, .025}, Point{2.025, .025}};
    // Two opposite sources cover the same cells; a wall covers the hit cell.
    // Revoking their occluded suffixes changes provenance while pixels stay put.
    FixedRaster masked(.05, {0, 0}, {{0, 0}, {110, 2}});
    RasterBatch seed;
    seed.anchor_poses.emplace("a", AnchorPose2D{{0, 0}, 0});
    seed.supports.push_back({"wall", AnchoredSupport{"a", {.05, {{40, 0}}, {{2.025, .025}}}}});
    for (int tile = 0; tile < 4; ++tile) {
        FreeMask row{};
        for (int bit = 0; bit < 32 && tile * 32 + bit <= 100; ++bit)
            row[bit / 8] |= 1 << (bit % 8);
        for (const auto* id : {"forward", "reverse"})
            seed.free_tiles.push_back({"a", {tile, 0}, row, FreeLayer::inferred, id});
    }
    seed.inferred_rays = {{"forward", "a", {{.025, .025}, {5.025, .025}}},
                          {"reverse", "a", {{5.025, .025}, {.025, .025}}}};
    require(masked.commit(seed), "same-pixel revocation seed failed");
    const auto masked_pixels = masked.current().grid->pixels;
    RasterBatch revoke;
    revoke.expected_revision = masked.current().revision;
    revoke.world_hits.push_back({{.025, .025}, {2.025, .025}});
    revoke.transient_hits.push_back({40, 0});
    require(masked.commit(revoke) && masked.current().content_changed,
            "same-pixel revocation was not marked persistent");
    require(masked.current().grid->pixels == masked_pixels,
            "masked revocation unexpectedly changed pixels");
    FreeEpisode overlap;
    for (int i = 0; i < 3; ++i) require(overlap.send({{0, BeamKind::hit, {.025, .025}, Point{6.025, .025}}})
        == StableFrameStatus::applied, "measured overlap rejected");
    for (int i = 0; i < 3; ++i) overlap.send({clear});
    overlap.restart();
    overlap.send({hit});
    require(overlap.pixel(80) == 0, "inferred revocation erased measured free");

    FreeEpisode independent;
    // Oppositely directed observation of the same row is an independent source.
    for (int i = 0; i < 3; ++i) independent.send({clear, {1, BeamKind::clear, {5.025, .025}, Point{.025, .025}}});
    const auto before_revoke = independent.evidence->persistent_revision();
    independent.send({hit});
    require(independent.evidence->persistent_revision() > before_revoke,
            "source revocation did not dirty the persistent cut");
    require(independent.pixel(80) == 0, "hit erased opposite valid inference");

    FreeEpisode corrected;
    for (int i = 0; i < 3; ++i) corrected.send({clear});
    corrected.restart();
    // A translated scanner on the same world line, with a different beam index.
    corrected.send({{99, BeamKind::hit, {1.025, .025}, Point{2.025, .025}}});
    require(corrected.pixel(20) == 0 && corrected.pixel(80) == 255, "translated hit did not revoke tail");
    corrected.restart();
    corrected.graph.anchors["a"] = {{.5, .5}, 0};
    ++corrected.graph.sequence;
    require(corrected.evidence->apply_graph(corrected.evidence->revision(), corrected.graph), "tail graph correction");
    require(corrected.pixel(90, 10) == 255 && corrected.pixel(30, 10) == 0, "graph correction revived tail");
    corrected.graph.anchors["a"] = {{0, 0}, 0};
    ++corrected.graph.sequence;
    require(corrected.evidence->apply_graph(corrected.evidence->revision(), corrected.graph), "tail graph return");
    require(corrected.pixel(80) == 255, "returning graph revived tail");
    for (int i = 0; i < 2; ++i) corrected.send({clear});
    require(corrected.pixel(80) == 255, "revoked ray reused stale three-frame qualification");
    corrected.send({clear});
    require(corrected.pixel(80) == 0, "fresh three-frame source did not renew inference");

    FreeEpisode failed;
    for (int i = 0; i < 3; ++i) failed.send({clear});
    const auto before = encode_checkpoint(failed.evidence->capture_checkpoint());
    require(failed.send({hit, {1, BeamKind::hit, {.025, .025}, Point{100.025, .025}},
                        {2, BeamKind::hit, {.025, .025}, Point{.025, 100.025}}}) == StableFrameStatus::capacity,
            "oversized revocation frame accepted");
    require(encode_checkpoint(failed.evidence->capture_checkpoint()) == before, "failed frame leaked revocation");
    failed.send({hit});
    require(failed.pixel(80) == 255, "valid retry did not revoke tail");

    FreeEpisode turned;
    for (int i = 0; i < 3; ++i) turned.send({clear});
    turned.send({{0, BeamKind::hit, {2.025, -1.025}, Point{2.025, .025}}});
    require(turned.pixel(80) == 0, "reused array index after rotation erased an independent ray");
    turned.graph.anchors["a"] = {{.5, .5}, .4};
    ++turned.graph.sequence;
    require(turned.evidence->apply_graph(turned.evidence->revision(), turned.graph), "rotated anchor rejected");
    turned.restart();
    turned.send({hit});
    auto rotated = turned.evidence->capture_checkpoint();
    for (const auto& tile : rotated.free_tiles) {
        if (tile.layer == FreeLayer::inferred && tile.tile_index == Cell{2, 0}) {
            require((tile.mask[2] & 1) == 0, "rotated anchor retained revoked local cell 80");
        }
    }

    FreeEpisode legacy;
    for (int i = 0; i < 3; ++i) legacy.send({clear});
    auto old = legacy.evidence->capture_checkpoint();
    old.free_tiles = legacy.evidence->free_tiles();
    old.inferred_rays.clear();
    old.format_version = 1;
    const auto old_bytes = encode_checkpoint(old);
    auto decoded = decode_checkpoint(old_bytes);
    require(encode_checkpoint(decoded) == old_bytes, "v1 bytes changed on decode");
    legacy.evidence = StableEvidence::restore_checkpoint(decoded, legacy.graph);
    legacy.send({hit});
    require(legacy.pixel(80) == 0, "v1 unclassified tail was discarded or claimed as inference");
    for (const auto& tile : legacy.evidence->capture_checkpoint().free_tiles)
        require(tile.layer == FreeLayer::legacy, "v1 masks were mislabeled measured");

    FreeEpisode corrupt;
    for (int i = 0; i < 3; ++i) corrupt.send({clear});
    auto damaged = corrupt.evidence->capture_checkpoint();
    damaged.inferred_rays.push_back(damaged.inferred_rays.front());
    bool rejected = false;
    try { StableEvidence::restore_checkpoint(damaged, corrupt.graph); }
    catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "duplicate checkpoint inferred source accepted");
    const auto valid = corrupt.evidence->capture_checkpoint();
    const auto refuses = [&](StableCheckpoint bad, std::string_view expected) {
        bool refused = false;
        try { StableEvidence::restore_checkpoint(bad, corrupt.graph); }
        catch (const std::invalid_argument& error) { refused = std::string_view(error.what()) == expected; }
        require(refused, "checkpoint source lookup changed validation or error order");
    };
    damaged = valid;
    damaged.free_tiles.front().source = "missing";
    refuses(damaged, "missing checkpoint inferred source");
    damaged = valid;
    damaged.free_tiles.front().anchor_id = "other";
    refuses(damaged, "missing checkpoint inferred source");
    damaged = valid;
    damaged.free_tiles.front().tile_index = {20, 20};
    refuses(damaged, "inferred mask exceeds its ray");
    damaged.inferred_rays.push_back(damaged.inferred_rays.front());
    refuses(damaged, "invalid checkpoint inferred source");
    damaged = valid;
    damaged.inferred_rays.front().anchor_id = "missing";
    refuses(damaged, "invalid checkpoint inferred source");
    damaged = valid;
    damaged.raster_checksum ^= 1;
    refuses(damaged, "checkpoint raster or active mask does not match its members");

    FreeEpisode subcell;
    for (int i = 0; i < 3; ++i) subcell.send({clear});
    subcell.send({{3, BeamKind::hit, {.025, .030}, Point{2.025, .032}}});
    require(subcell.pixel(80) == 255, "sub-cell SDK alignment change prevented tail revocation");

    FreeEpisode repeated;
    for (int i = 0; i < 3; ++i) repeated.send({clear});
    const auto first_content = repeated.evidence->persistent_revision();
    for (int i = 3; i < 100; ++i) repeated.send({clear});
    require(repeated.evidence->persistent_revision() == first_content,
            "unchanged clear triggered another persistent checkpoint");
    require(repeated.evidence->evidence_revision() == 100,
            "save suppression stopped the runtime evidence watermark");
    require(repeated.evidence->capture_checkpoint().inferred_rays.size() == 1,
            "repeated ray observations accumulated persistent sources");
    const auto unchanged_pixels = repeated.evidence->raster().grid->pixels;
    for (int i = 0; i < 3; ++i) repeated.send({clear,
        {1, BeamKind::clear, {5.025, .025}, Point{.025, .025}}});
    require(repeated.evidence->persistent_revision() > first_content,
            "same-pixel independent source did not dirty the persistent cut");
    require(repeated.evidence->raster().grid->pixels == unchanged_pixels,
            "independent source fixture changed pixels");
    const auto latest = repeated.evidence->capture_checkpoint();
    require(latest.evidence_revision == 103, "real checkpoint omitted latest runtime watermark");
    repeated.restart();
    require(repeated.evidence->persistent_revision() == latest.evidence_revision,
            "restored owner did not start at its committed watermark");

    FreeEpisode translated;
    for (int i = 0; i < 3; ++i) translated.send({{0, BeamKind::clear,
        {.025 + .03 * i, .025}, Point{5.025 + .03 * i, .025}}});
    require(translated.pixel(80) == 0, "translation added a new three-frame qualification gate");
    require(translated.pixel(101) == 255, "translation inferred an endpoint without three observations");
}

void check_original_v1_checkpoint() {
    const auto* file = std::getenv("MV_V1_CHECKPOINT");
    if (!file) return;
    std::ifstream input(file, std::ios::binary);
    require(input.good(), "missing original v1 fixture");
    const std::vector<std::uint8_t> bytes{std::istreambuf_iterator<char>(input), {}};
    const auto saved = decode_checkpoint(bytes);
    require(saved.format_version == 1 && encode_checkpoint(saved) == bytes, "original v1 bytes changed");
    auto loaded = saved.graph;
    loaded.reference_generation = "verified-v1-import";
    ++loaded.sequence;
    const auto restored = StableEvidence::restore_checkpoint(saved, loaded);
    const auto migrated = restored->capture_checkpoint();
    require(migrated.raster_checksum == saved.raster_checksum && migrated.inferred_rays.empty(),
            "original v1 grid or inference identity changed");
    for (const auto& tile : migrated.free_tiles) require(tile.layer == FreeLayer::legacy && tile.source.empty(),
            "original v1 evidence was reclassified");
}

void check_occlusion_bucket_boundaries() {
    constexpr double pi = 3.14159265358979323846;
    for (unsigned direction = 0; direction < 8; ++direction) {
        FreeEpisode episode;
        const double c = std::cos(direction * pi / 4), s = std::sin(direction * pi / 4);
        const Point start{-.4, -.4};
        const RaySegment ray{start, {start.x + 5 * c, start.y + 5 * s}};
        for (int frame = 0; frame < 3; ++frame)
            episode.send({{0, BeamKind::clear, ray.origin, ray.endpoint}});
        std::vector<Cell> cells;
        require(detail::evidence_cells(ray, .05, cells) == FrameStatus::applied, "boundary ray invalid");
        const auto tail = cells[cells.size() * 4 / 5];
        require(episode.pixel(tail.x, tail.y) == 0, "boundary tail was not inferred");
        const Point hit{start.x + 2 * c, start.y + 2 * s};
        episode.send({{99, BeamKind::hit, start, hit}, {100, BeamKind::hit, start, hit}});
        require(episode.pixel(tail.x, tail.y) == 255,
                "negative, diagonal or bucket-edge occlusion candidate was missed");
    }
}

void check_source_capacity_replacement() {
    if (!std::getenv("MV_CAPACITY_TEST")) return;
    FixedRaster raster(.05, {0, 0}, {{0, 0}, {1, 1}});
    RasterBatch batch;
    batch.anchor_poses.emplace("a", AnchorPose2D{{0, 0}, 0});
    FreeMask bit{};
    bit[0] = 1;
    const auto add = [&](std::string id) {
        batch.inferred_rays.push_back({id, "a", {{.025, .025}, {5.025, .025}}});
        batch.free_tiles.push_back({"a", {0, 0}, bit, FreeLayer::inferred, id});
    };
    for (unsigned i = 0; i < 100'000; ++i) add("capacity-" + std::to_string(i));
    require(raster.commit(batch), "could not populate existing source capacity");
    batch = {};
    batch.expected_revision = raster.current().revision;
    add("new-source");
    bool rejected = false;
    try { raster.commit(batch); }
    catch (const std::length_error&) { rejected = true; }
    require(rejected && raster.current().revision == batch.expected_revision
        && !raster.free_mask("a", {0, 0}, FreeLayer::inferred, "new-source"),
        "capacity overflow leaked a source or revision");
    RasterBatch normal;
    normal.expected_revision = raster.current().revision;
    normal.free_tiles.push_back({"a", {1, 0}, bit, FreeLayer::measured});
    require(raster.commit(normal), "capacity permanently blocked a normal measured frame");
    batch.expected_revision = raster.current().revision;
    batch.free_tiles.push_back({"a", {0, 0}, std::nullopt, FreeLayer::inferred, "capacity-0"});
    require(raster.commit(batch), "capacity rejected same-transaction retired source replacement");
    require(!raster.free_mask("a", {0, 0}, FreeLayer::inferred, "capacity-0")
        && raster.free_mask("a", {0, 0}, FreeLayer::inferred, "new-source").has_value(),
        "retired replacement did not preserve its source ownership");
    RasterBatch revoke;
    revoke.expected_revision = raster.current().revision;
    revoke.transient_hits.push_back({0, 0});
    require(raster.commit(revoke), "could not retire saturated source records");
    require(raster.inferred_rays().empty(), "revoked sources still consume capacity");
    batch = {};
    batch.expected_revision = raster.current().revision;
    add("after-retirement");
    require(raster.commit(batch), "source capacity did not recover after retirement");
}

void check_saturated_live_frame() {
    if (!std::getenv("MV_CAPACITY_TEST")) return;
    const AnchorPose2D anchor{{0, 0}, 0};
    const RasterExtent extent{{0, 0}, {120, 80}};
    StableEvidence empty({0, 0}, extent);
    require(empty.apply_graph(0, {1, "map", std::string(64, 'a'), {{"a", anchor}}, {}}), "saturated graph");
    auto saved = empty.capture_checkpoint();
    {
        FixedRaster filled(.05, {0, 0}, extent);
        RasterBatch fill;
        fill.anchor_poses.emplace("a", anchor);
        for (unsigned i = 0; i < 100'000; ++i) {
            const bool single = i == 99'999;
            const auto id = "saturated-" + std::to_string(i);
            const double x = single ? .525 : .025;
            FreeMask mask{};
            mask[single ? 1 : 0] = single ? 4 : 1;
            fill.inferred_rays.push_back({id, "a", {{x, .025}, {x + .05, .025}}});
            fill.free_tiles.push_back({"a", {0, 0}, mask, FreeLayer::inferred, id});
        }
        FreeMask legacy{}, measured{};
        legacy[1] = 64;  // Local cell (14, 0), independent of saturated sources.
        measured[1] = 128;
        fill.free_tiles.push_back({"a", {0, 0}, legacy, FreeLayer::legacy});
        fill.free_tiles.push_back({"a", {0, 0}, measured, FreeLayer::measured});
        require(filled.commit(fill), "could not fill actual inferred capacity");
        saved.free_tiles = filled.classified_free_tiles();
        saved.inferred_rays = filled.inferred_rays();
        saved.raster_checksum = 14695981039346656037ull;
        for (const auto byte : filled.current().grid->pixels) {
            saved.raster_checksum = (saved.raster_checksum ^ byte) * 1099511628211ull;
        }
    }
    if (const auto* path = std::getenv("MV_SATURATED_CHECKPOINT")) {
        const auto bytes = encode_checkpoint(saved);
        std::ofstream file(path, std::ios::binary);
        file.write(reinterpret_cast<const char*>(bytes.data()), bytes.size());
        require(static_cast<bool>(file), "could not write saturated checkpoint fixture");
    }
    auto evidence = StableEvidence::restore_checkpoint(saved, saved.graph);
    auto graph = saved.graph;
    GeometryScan scan{{{"boot", "lidar", 1, 1}, 0, 0, "map", {}, {}}, 0, 0, 0, "boot", "laser", {}};
    const auto pixel = [&](int x, int y) {
        const auto& grid = *evidence->raster().grid;
        return grid.pixels.at((y - grid.extent.lower.y) * (grid.extent.upper.x - grid.extent.lower.x)
            + x - grid.extent.lower.x);
    };
    const auto send = [&](unsigned frame, int retire) {
        const auto stamp = 1'000'000'000ULL + frame * 100'000'000ULL;
        scan.key.sequence = frame + 1;
        scan.key.ros_stamp_ns = scan.sample_steady_ns = scan.received_steady_ns = stamp;
        scan.beams.clear();
        for (unsigned i = 0; i < 18; ++i) scan.beams.push_back({i, BeamKind::hit, {.025, 1.025},
            Point{2.025, 1.025 + .045 * i}});
        scan.beams.push_back({18, BeamKind::clear, {.025, 2.025}, Point{5.025, 2.025}});
        scan.beams.push_back({19, BeamKind::clear, {.025, 2.075}, Point{5.025, 2.075}});
        if (retire) {
            const double x = retire == 1 ? .525 : .025;
            scan.beams.push_back({20, BeamKind::hit, {x - .05, .025}, Point{x, .025}});
        }
        require(evidence->consume(evidence->revision(), {graph.sequence, "a", anchor}, scan,
            &n10plus_geometry_profile, stamp).status == StableFrameStatus::applied,
            "full inferred capacity rejected the mandatory mixed frame");
    };
    for (unsigned frame = 0; frame < 11; ++frame) {
        send(frame, 0);
        if (frame == 2) require(pixel(80, 40) == 255 && pixel(80, 41) == 255,
            "saturated inference published deferred free");
    }
    // Measured free retains its original count AND one-second span; the wall
    // independently retains the original N10 frame/time qualification.
    require(pixel(20, 20) == 0, "saturated inference discarded confirmed measured free");
    require(pixel(14, 0) == 0 && pixel(15, 0) == 0, "saturated admission erased legacy/measured evidence");
    require(!evidence->supports().empty() && pixel(40, 20) == 100,
        "deferred inference prevented the original wall qualification/occupancy");
    const auto saturated = evidence->capture_checkpoint();
    require(saturated.inferred_rays.size() == saved.inferred_rays.size()
        && std::equal(saved.inferred_rays.begin(), saved.inferred_rays.end(), saturated.inferred_rays.begin(),
            [](const auto& a, const auto& b) {
                return a.id == b.id && a.anchor_id == b.anchor_id
                    && a.ray.origin.x == b.ray.origin.x && a.ray.origin.y == b.ray.origin.y
                    && a.ray.endpoint.x == b.ray.endpoint.x && a.ray.endpoint.y == b.ray.endpoint.y;
            }), "live admission evicted or changed an existing saturated source");
    // A graph correction at capacity is still its own complete strict cut.
    ++graph.sequence;
    graph.anchors.at("a").translation = {.05, .05};
    require(evidence->apply_graph(evidence->revision(), graph), "capacity rejected graph correction");
    require(pixel(41, 21) == 100 && pixel(1, 1) == 0, "saturated graph correction lost committed evidence");
    send(11, 1);  // Exactly one slot; lexicographically first new ID wins.
    auto one = evidence->capture_checkpoint();
    require(one.inferred_rays.size() == 100'000 && pixel(80, 41) == 0 && pixel(80, 42) == 255,
        "retired slot was not deterministically reused, or deferred source leaked");
    require(std::none_of(one.inferred_rays.begin(), one.inferred_rays.end(),
        [](const auto& ray) { return ray.id == "saturated-99999"; }), "retired source kept its slot");
    send(12, 2);  // The old shared cell retires 99,999 sources, and retry B fits.
    const auto accepted = evidence->capture_checkpoint();
    const auto retained = [&](FreeLayer layer, std::uint8_t bit) {
        return std::any_of(accepted.free_tiles.begin(), accepted.free_tiles.end(), [&](const auto& tile) {
            return tile.layer == layer && tile.tile_index == Cell{0, 0} && (tile.mask[1] & bit) != 0;
        });
    };
    require(retained(FreeLayer::legacy, 64) && retained(FreeLayer::measured, 128),
        "source retirement changed independent legacy/measured contributions");
    require(accepted.inferred_rays.size() == 2 && pixel(80, 41) == 0 && pixel(80, 42) == 0,
        "deferred source could not retry immediately after capacity was released");
    const auto revision = evidence->revision();
    const auto previous = evidence->raster().grid;
    require(evidence->consume(revision, {graph.sequence, "a", anchor}, scan,
        &n10plus_geometry_profile, scan.sample_steady_ns).status == StableFrameStatus::duplicate
        && evidence->revision() == revision && evidence->raster().grid == previous,
        "duplicate admission changed a committed saturated/released frame");
    send(13, 0);
    require(evidence->capture_checkpoint().inferred_rays.size() == 2, "repeated admitted rays grew duplicate sources");

    // Strict restoration must validate all supplied records, never apply live
    // optional admission or silently trim a valid but over-capacity snapshot.
    auto oversized = saved;
    oversized.inferred_rays.push_back({"strict-extra", "a", {{.025, .025}, {.075, .025}}});
    FreeMask bit{};
    bit[0] = 1;
    oversized.free_tiles.push_back({"a", {0, 0}, bit, FreeLayer::inferred, "strict-extra"});
    bool rejected = false;
    try { StableEvidence::restore_checkpoint(oversized, oversized.graph); }
    catch (const std::length_error& error) { rejected = std::string_view(error.what()) == "inferred source capacity"; }
    require(rejected, "strict restore trimmed or accepted excess inferred records");
    oversized.inferred_rays.back().anchor_id = "missing";
    rejected = false;
    try { StableEvidence::restore_checkpoint(oversized, oversized.graph); }
    catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "strict restore did not validate a corrupt excess source");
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
    const auto started = std::chrono::steady_clock::now();
    const auto status = frame_status(
        evidence.consume(expected, basis, scan, use_profile ? &profile : nullptr, now, true).status);
    if (std::getenv("MV_PROFILE")) frame_durations.push_back(
        std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - started).count());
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
            //Compatible: frozen legacy traces still carry the removed gap field.
            double legacy_gap;
            read(input, profile.profile_id, profile.evidence_digest, profile.range_sigma_m,
                 profile.odom_translation_error_m, profile.odom_yaw_error_rad, profile.max_scan_distortion_m,
                 profile.cluster_gap_m, profile.cluster_gap_per_m, profile.stable_residual_m,
                 profile.motion_residual_m, profile.min_common_fraction, profile.min_independent_frames,
                 profile.min_span_s, legacy_gap);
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
        check_inferred_tail_revocation();
        check_free_provenance_lifecycle();
        check_original_v1_checkpoint();
        check_occlusion_bucket_boundaries();
        check_source_capacity_replacement();
        check_saturated_live_frame();
        check_long_wall_and_moving_target();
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
        if (!frame_durations.empty()) {
            std::sort(frame_durations.begin(), frame_durations.end());
            std::cerr << "consume frames=" << frame_durations.size()
                      << " p50_ns=" << frame_durations[frame_durations.size() / 2]
                      << " p95_ns=" << frame_durations[frame_durations.size() * 95 / 100] << '\n';
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
