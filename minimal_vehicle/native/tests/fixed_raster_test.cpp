#include "fixed_raster.hpp"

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
        replay(input);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
