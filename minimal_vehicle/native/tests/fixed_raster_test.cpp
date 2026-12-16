#include "fixed_raster.hpp"

#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <tuple>
#include <utility>

namespace {

using namespace minimal_vehicle::native;
using TileKey = std::tuple<std::string, std::int64_t, std::int64_t>;

void check_center_sampling() {
    FreeMask full;
    full.fill(0xff);
    for (const auto layer : {FreeLayer::measured, FreeLayer::inferred}) {
        for (const double yaw : {0., .37}) {
            const Point origin = yaw ? Point{.073, -.119} : Point{0, 0};
            const Point offset = yaw ? Point{-.43, -.72} : Point{.015, .015};
            FixedRaster raster(.03, origin, {{-1, -1}, {1, 1}}, FixedRaster::Mode::cells);
            RasterBatch batch;
            batch.anchor_poses["a"] = {offset, yaw};
            for (int y = 0; y < 3; ++y)
                for (int x = 0; x < 3; ++x)
                    batch.free_tiles.push_back({"a", {x, y}, full, layer});
            raster.commit(batch);
            // Enumerate the whole bounding box independently, including the exterior.
            for (int y = -70; y <= 120; ++y) {
                for (int x = -70; x <= 120; ++x) {
                    const double dx = origin.x + (x + .5) * .03 - offset.x;
                    const double dy = origin.y + (y + .5) * .03 - offset.y;
                    const double u = dx * std::cos(yaw) + dy * std::sin(yaw);
                    const double v = dy * std::cos(yaw) - dx * std::sin(yaw);
                    const bool expected = yaw ? u >= 0 && v >= 0 && u < 2.88 && v < 2.88
                                              : x >= 0 && x < 96 && y >= 0 && y < 96;
                    const auto cell = raster.cell_evidence({x, y});
                    if (cell.measured != (expected && layer == FreeLayer::measured)
                        || cell.inferred != (expected && layer == FreeLayer::inferred))
                        throw std::runtime_error("incorrect centre ownership at " + std::to_string(x)
                                                 + "," + std::to_string(y));
                }
            }
        }
    }
}

void check_boundary_and_partial_overlap() {
    FixedRaster raster(.03, {0, 0}, {{-64, -1}, {1, 2}}, FixedRaster::Mode::cells);
    RasterBatch batch;
    batch.anchor_poses["a"] = {{.015, 0}, 0};
    FreeMask left{}, right{};
    left[3] = 0x80;
    right[0] = 0x05;  // Gap at -31.
    batch.free_tiles = {{"a", {-2, 0}, left, FreeLayer::measured},
                        {"a", {-1, 0}, right, FreeLayer::inferred}};
    raster.commit(batch);
    const auto edge = raster.cell_evidence({-32, 0});
    if (edge.measured || !edge.inferred || !raster.cell_evidence({-33, 0}).measured
        || raster.cell_evidence({-31, 0}).inferred || !raster.cell_evidence({-30, 0}).inferred)
        throw std::runtime_error("negative half-open boundary or sparse hole changed");
    batch = {};
    batch.expected_revision = raster.current().revision;
    batch.inferred_invalidations = {{-31, 0}};  // Only partial overlap with the bit at -32.
    raster.commit(batch);
    if (raster.cell_evidence({-32, 0}).inferred || !raster.cell_evidence({-30, 0}).inferred)
        throw std::runtime_error("partial overlap did not revoke exactly one inferred bit");
}

void check_inferred_revocation() {
    FixedRaster raster(.03, {0, 0}, {{-64, -64}, {64, 64}}, FixedRaster::Mode::cells);
    const Cell tile{-1, -1};
    FreeMask mask{};
    mask.back() = 0xc0;  // World (-2,-1) and (-1,-1) before correction.
    RasterBatch batch;
    const auto commit = [&] {
        batch.expected_revision = raster.current().revision;
        if (!raster.commit(batch)) throw std::runtime_error("revocation fixture commit failed");
        batch = {};
    };
    for (const auto* anchor : {"a", "b"}) {
        batch.anchor_poses.emplace(anchor, AnchorPose2D{{0, 0}, 0});
        batch.free_tiles.push_back({anchor, tile, mask, FreeLayer::inferred});
    }
    batch.free_tiles.push_back({"a", tile, mask, FreeLayer::measured});
    commit();

    // Move one contributor across the tile boundary. Invalidate at both the
    // new and old projections in this cut, including a repeated ray step.
    batch.anchor_poses.emplace("b", AnchorPose2D{{.96, 0}, 0});
    batch.inferred_invalidations = {{-1, -1}, {-1, -1}, {30, -1}};
    commit();
    FreeMask left{}, right{};
    left.back() = 0x40;
    right.back() = 0x80;
    if (raster.free_mask("a", tile, FreeLayer::inferred) != left
        || raster.free_mask("b", tile, FreeLayer::inferred) != right)
        throw std::runtime_error("revocation used the wrong projection");

    // Removing b from the old cells must not hide a from subsequent rays.
    batch.inferred_invalidations = {{-2, -1}, {31, -1}};
    commit();
    batch.anchor_poses.emplace("b", AnchorPose2D{{0, 0}, 0});
    commit();
    if (raster.free_mask("a", tile, FreeLayer::inferred)
        || raster.free_mask("b", tile, FreeLayer::inferred)
        || raster.free_mask("a", tile, FreeLayer::measured) != mask)
        throw std::runtime_error("revoked evidence returned or measured evidence was lost");
}

void check_sparse_support_queries() {
    FixedRaster raster(0.05, {0, 0}, {{-4, -4}, {100, 100}});
    const RasterExtent huge{{-1'000'000'000, -1'000'000'000}, {1'000'000'000, 1'000'000'000}};
    const auto expect = [&](RasterExtent bounds, std::vector<std::string> ids) {
        if (raster.nearby_supports(bounds) != std::optional{ids}) {
            throw std::runtime_error("sparse support query returned incorrect IDs");
        }
    };
    expect(huge, {});
    RasterBatch batch;
    batch.anchor_poses.emplace("a", AnchorPose2D{{0, 0}, 0});
    const auto support = [](std::string id, std::vector<Cell> cells) {
        return SupportEdit{std::move(id), AnchoredSupport{"a", {0.05, std::move(cells), {}}}};
    };
    batch.supports.push_back(support("wall", {{-2, -2}, {-2, -1}, {-2, 0}, {-2, 60}}));
    for (unsigned i = 0; i < 8; ++i) {
        batch.supports.push_back(support("s" + std::to_string(i), {{2, 2}}));
    }
    FreeMask free{};
    free.fill(255);
    batch.free_tiles.push_back({"a", {1, 1}, free});
    if (!raster.commit(batch)) throw std::runtime_error("query fixture commit failed");
    expect({{-2, -2}, {-1, 0}}, {"wall"});
    expect({{-3, -3}, {-2, 61}}, {});
    expect({{-2, 1}, {-1, 60}}, {});
    expect({{32, 32}, {64, 64}}, {});  // Free-only region.
    expect({{2, 2}, {3, 3}}, {"s0", "s1", "s2", "s3", "s4", "s5", "s6", "s7"});
    if (raster.nearby_supports(huge)) throw std::runtime_error("nine IDs were not ambiguous");

    batch = {};
    batch.expected_revision = raster.current().revision;
    batch.supports.push_back({"s7", std::nullopt});
    if (!raster.commit(batch)) throw std::runtime_error("support removal failed");
    const std::vector<std::string> retained{"s0", "s1", "s2", "s3", "s4", "s5", "s6", "wall"};
    expect(huge, retained);
    expect(huge, retained);

    // Hold all records fixed while increasing only the unrecorded query area.
    for (const auto bounds : {RasterExtent{{-4, -4}, {100, 100}}, huge}) {
        const auto start = std::chrono::steady_clock::now();
        for (unsigned i = 0; i < 20'000; ++i) expect(bounds, retained);
        std::cerr << "sparse_query width=" << bounds.upper.x - bounds.lower.x
                  << " repeats=20000 ns="
                  << std::chrono::duration_cast<std::chrono::nanoseconds>(
                         std::chrono::steady_clock::now() - start).count() << '\n';
    }

    // Stale and failed edits cannot publish part of the occupied index.
    batch.expected_revision = 0;
    batch.supports = {{"wall", std::nullopt}};
    if (raster.commit(batch)) throw std::runtime_error("stale index edit accepted");
    expect(huge, retained);
    batch.expected_revision = raster.current().revision;
    batch.minimum_extent = huge;
    try {
        raster.commit(batch);
        throw std::runtime_error("oversized index edit accepted");
    } catch (const std::length_error&) {
        expect(huge, retained);
    }
    batch.minimum_extent.reset();
    batch.anchor_poses.emplace("a", AnchorPose2D{{0.5, 0.5}, 0});
    batch.supports.clear();
    if (!raster.commit(batch)) throw std::runtime_error("anchor correction failed");
    expect({{-2, -2}, {-1, 61}}, {});
    expect({{8, 8}, {9, 71}}, {"wall"});
    batch = {};
    batch.expected_revision = raster.current().revision;
    batch.supports.push_back({"wall", std::nullopt});
    if (!raster.commit(batch)) throw std::runtime_error("last column removal failed");
    expect({{8, 8}, {9, 71}}, {});
}

template<class... Fields>
void read(std::istream& input, Fields&... fields) {
    if (!(input >> ... >> fields)) {
        throw std::runtime_error("incomplete raster trace row");
    }
}

void emit(std::string_view tag, const FixedRaster& raster,
          const std::shared_ptr<const FixedGrid>& previous, const std::set<TileKey>& tiles) {
    constexpr std::string_view hex = "0123456789abcdef";
    const auto& cut = raster.current();
    const auto& grid = *cut.grid;
    const auto& bounds = grid.extent;
    const auto is_new = cut.grid != previous;
    if (previous && grid.version != previous->version + is_new) {
        throw std::runtime_error("grid version and object identity disagree");
    }
    std::cout << tag << ' ' << cut.revision << ' ' << is_new << ' '
              << bounds.lower.x << ' ' << bounds.lower.y << ' '
              << bounds.upper.x << ' ' << bounds.upper.y << ' ';
    for (const auto byte : grid.pixels) {
        std::cout << hex[byte >> 4] << hex[byte & 15];
    }
    std::cout << "\nT";
    for (const auto tile : cut.dirty_tiles) {
        std::cout << ' ' << tile.x << ' ' << tile.y;
    }
    std::cout << '\n';
    for (const auto& [anchor, x, y] : tiles) {
        if (const auto mask = raster.free_mask(anchor, {x, y})) {
            std::cout << "F " << anchor << ' ' << x << ' ' << y;
            for (std::size_t bit = 0; bit < mask->size() * 8; ++bit) {
                if ((*mask)[bit / 8] & (1u << (bit % 8))) {
                    std::cout << ' ' << bit;
                }
            }
            std::cout << '\n';
        }
    }
    std::cout << "E\n";
}

void replay(std::istream& input) {
    char tag;
    double resolution;
    Point origin;
    RasterExtent extent{{0, 0}, {}};
    read(input, tag, resolution, origin.x, origin.y, extent.upper.x, extent.upper.y);
    if (tag != 'L') {
        throw std::runtime_error("missing initial lattice");
    }
    FixedRaster raster(resolution, origin, extent);
    std::set<TileKey> tiles;
    RasterBatch batch;
    std::string line;
    std::getline(input, line);
    while (std::getline(input, line)) {
        std::istringstream row(line);
        read(row, tag);
        if (tag == 'B') {
            batch = {};
            read(row, batch.expected_revision);
        } else if (tag == 'A') {
            std::string anchor;
            AnchorPose2D pose;
            read(row, anchor, pose.translation.x, pose.translation.y, pose.yaw);
            batch.anchor_poses.emplace(anchor, pose);
        } else if (tag == 'S') {
            std::string id, anchor;
            read(row, id, anchor);
            SupportGeometry geometry{resolution, {}, {}};
            Cell cell;
            while (row >> cell.x) {
                read(row, cell.y);
                geometry.local_cells.push_back(cell);
                geometry.local_endpoints.push_back({(static_cast<double>(cell.x) + .5) * resolution,
                                                    (static_cast<double>(cell.y) + .5) * resolution});
            }
            batch.supports.push_back({id, AnchoredSupport{anchor, std::move(geometry)}});
        } else if (tag == 'R') {
            std::string id;
            read(row, id);
            batch.supports.push_back({id, std::nullopt});
        } else if (tag == 'F' || tag == 'D') {
            std::string anchor;
            Cell index;
            read(row, anchor, index.x, index.y);
            FreeMask mask{};
            unsigned bit;
            while (row >> bit) {
                if (bit >= mask.size() * 8) {
                    throw std::runtime_error("invalid local bit index");
                }
                mask[bit / 8] |= static_cast<std::uint8_t>(1u << (bit % 8));
            }
            batch.free_tiles.push_back({anchor, index, tag == 'F' ? std::optional{mask} : std::nullopt});
            tiles.emplace(anchor, index.x, index.y);
        } else if (tag == 'H') {
            RasterExtent minimum;
            read(row, minimum.lower.x, minimum.lower.y, minimum.upper.x, minimum.upper.y);
            batch.minimum_extent = minimum;
        } else if (tag == 'E') {
            const auto previous = raster.current().grid;
            auto status = "OK";
            if (batch.expected_revision != raster.current().revision) {
                if (raster.commit(batch)) {
                    throw std::runtime_error("stale cut accepted");
                }
                status = "STALE";
            } else {
                try {
                    if (!raster.commit(batch)) {
                        throw std::runtime_error("accepted cut rejected");
                    }
                } catch (const std::length_error& error) {
                    if (std::string_view(error.what()) != "coverage_limit: fixed extent") {
                        throw;
                    }
                    status = "LIMIT";
                }
            }
            const auto& grid = *raster.current().grid;
            if (grid.origin.x != origin.x + static_cast<double>(grid.extent.lower.x) * resolution
                || grid.origin.y != origin.y + static_cast<double>(grid.extent.lower.y) * resolution) {
                throw std::runtime_error("published origin moved off the persistent lattice");
            }
            emit(status, raster, previous, tiles);
        } else {
            throw std::runtime_error("unknown raster trace row");
        }
    }
}

}  // namespace

int main(int argc, char** argv) {
    try {
        if (argc != 2) {
            throw std::runtime_error("usage: fixed_raster_test TRACE");
        }
        std::ifstream input(argv[1]);
        if (!input) {
            throw std::runtime_error("could not open raster trace");
        }
        check_center_sampling();
        check_boundary_and_partial_overlap();
        check_inferred_revocation();
        check_sparse_support_queries();
        replay(input);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
