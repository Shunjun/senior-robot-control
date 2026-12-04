#include "fixed_projection.hpp"

#include <algorithm>
#include <fstream>
#include <iostream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <variant>

namespace {

using namespace minimal_vehicle::native;

struct Member {
    std::variant<SupportGeometry, FreeTileGeometry> geometry;
    std::vector<Cell> occupied;
    std::vector<Cell> free;
};

template<class... Fields>
void read(std::istream& input, Fields&... fields) {
    if (!(input >> ... >> fields)) {
        throw std::runtime_error("incomplete projection trace row");
    }
}

void emit_cells(char tag, const std::vector<Cell>& cells) {
    std::cout << tag << ' ' << cells.size();
    for (const auto cell : cells) {
        std::cout << ' ' << cell.x << ' ' << cell.y;
    }
    std::cout << '\n';
}

void project(const FixedProjection& raster, Member& member, AnchorPose2D pose) {
    if (const auto* support = std::get_if<SupportGeometry>(&member.geometry)) {
        member.occupied = raster.support_projection(*support, pose);
        emit_cells('S', member.occupied);
    } else {
        auto output = raster.free_projection(std::get<FreeTileGeometry>(member.geometry), pose);
        member.free = std::move(output.free);
        emit_cells('F', member.free);
        std::cout << 'B' << ' ' << output.overlaps.size();
        for (const auto& [target, local] : output.overlaps) {
            std::cout << ' ' << target.x << ' ' << target.y << ' ' << local.x << ' ' << local.y;
        }
        std::cout << '\n';
    }
}

SupportGeometry read_support(std::istream& input, double resolution) {
    std::size_t cells, endpoints;
    read(input, cells, endpoints);
    SupportGeometry support{resolution, std::vector<Cell>(cells), std::vector<Point>(endpoints)};
    for (auto& cell : support.local_cells) {
        read(input, cell.x, cell.y);
    }
    for (auto& point : support.local_endpoints) {
        read(input, point.x, point.y);
    }
    return support;
}

FreeTileGeometry read_free(std::istream& input, double resolution) {
    FreeTileGeometry tile{resolution, {}};
    read(input, tile.tile_index.x, tile.tile_index.y);
    for (auto& byte : tile.active_mask) {
        unsigned value;
        read(input, value);
        if (value > 255) {
            throw std::runtime_error("invalid mask byte");
        }
        byte = static_cast<std::uint8_t>(value);
    }
    return tile;
}

void check_capacity(const FixedProjection& raster, double resolution) {
    try {
        raster.support_projection({resolution, {{0, 0}}, {}}, {{0, 0}, 0});
    } catch (const std::length_error& error) {
        if (std::string_view(error.what()) == "fixed_capacity: projected region") {
            std::cout << "X projected_region\n";
            return;
        }
        throw;
    }
    throw std::runtime_error("oversized projection succeeded");
}

void composite(std::istream& input, const std::unordered_map<std::string, Member>& members) {
    Cell lower, upper;
    read(input, lower.x, lower.y, upper.x, upper.y);
    // The old oracle publishes this extent. C++ only evaluates requested cells
    // from the retained member outputs in persistent lattice coordinates.
    std::cout << 'C';
    Cell cell;
    while (input >> cell.x) {
        read(input, cell.y);
        if (cell.x < lower.x || cell.x >= upper.x || cell.y < lower.y || cell.y >= upper.y) {
            throw std::runtime_error("probe is outside the dense view");
        }
        bool occupied = false;
        bool free = false;
        for (const auto& entry : members) {
            const auto& member = entry.second;
            occupied |= std::find(member.occupied.begin(), member.occupied.end(), cell)
                != member.occupied.end();
            free |= std::find(member.free.begin(), member.free.end(), cell) != member.free.end();
        }
        std::cout << ' ' << static_cast<int>(raster_value(occupied, free));
    }
    std::cout << '\n';
}

void replay(std::istream& input) {
    std::optional<FixedProjection> raster;
    std::unordered_map<std::string, Member> members;
    std::string line;
    while (std::getline(input, line)) {
        std::istringstream row(line);
        char tag;
        read(row, tag);
        if (tag == 'L') {
            double resolution;
            Point origin;
            read(row, resolution, origin.x, origin.y);
            raster.emplace(resolution, origin);
            members.clear();
            continue;
        }
        if (!raster) {
            throw std::runtime_error("missing projection lattice");
        }
        if (tag == 'P') {
            std::vector<Cell> cells;
            Point point;
            while (row >> point.x) {
                read(row, point.y);
                cells.push_back(raster->cell_at(point));
            }
            emit_cells(tag, cells);
        } else if (tag == 'C') {
            composite(row, members);
        } else if (tag == 'X') {
            double resolution;
            read(row, resolution);
            check_capacity(*raster, resolution);
        } else if (tag == 'A' || tag == 'S' || tag == 'F') {
            std::string name;
            AnchorPose2D pose;
            read(row, name);
            if (tag == 'A') {
                read(row, pose.translation.x, pose.translation.y, pose.yaw);
            } else {
                double resolution;
                read(row, resolution, pose.translation.x, pose.translation.y, pose.yaw);
                Member member;
                if (tag == 'S') {
                    member.geometry = read_support(row, resolution);
                } else {
                    member.geometry = read_free(row, resolution);
                }
                members.insert_or_assign(name, std::move(member));
            }
            project(*raster, members.at(name), pose);
        } else {
            throw std::runtime_error("unknown projection trace row");
        }
    }
}

}  // namespace

int main(int argc, char** argv) {
    try {
        if (argc != 2) {
            throw std::runtime_error("usage: fixed_projection_test TRACE");
        }
        std::ifstream input(argv[1]);
        if (!input) {
            throw std::runtime_error("could not open projection trace");
        }
        replay(input);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
