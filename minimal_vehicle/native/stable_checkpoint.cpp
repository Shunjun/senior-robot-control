#include "stable_evidence.hpp"
#include "cell_evidence.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string_view>

namespace minimal_vehicle::native {
namespace {

constexpr std::string_view magic{"MVFIXED\0", 8};
constexpr std::uint32_t version = 5;
constexpr std::size_t length_offset = 12;
static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559);

struct Writer {
    std::vector<std::uint8_t> bytes;

    void integer(std::uint64_t value, unsigned width = 8) {
        for (unsigned i = 0; i < width; ++i) {
            bytes.push_back(static_cast<std::uint8_t>(value >> (i * 8)));
        }
    }

    void count(std::size_t size) {
        if (size > std::numeric_limits<std::uint32_t>::max()) {
            throw std::length_error("checkpoint list exceeds its encoded width");
        }
        integer(size, 4);
    }

    void text(const std::string& value) {
        count(value.size());
        bytes.insert(bytes.end(), value.begin(), value.end());
    }

    void real(double value) {
        if (!std::isfinite(value)) {
            throw std::invalid_argument("checkpoint coordinate is not finite");
        }
        std::uint64_t bits;
        std::memcpy(&bits, &value, sizeof(bits));
        integer(bits);
    }

    void point(Point value) { real(value.x); real(value.y); }
    void cell(Cell value) {
        integer(static_cast<std::uint64_t>(value.x));
        integer(static_cast<std::uint64_t>(value.y));
    }

    void points(const std::vector<Point>& values) {
        count(values.size());
        for (const auto value : values) {
            point(value);
        }
    }

    void key(const GeometryScanKey& value) {
        text(value.source.backend_boot);
        text(value.source.bridge_boot_id);
        integer(value.source.capture_generation);
        integer(value.source.clock_generation);
        integer(value.sequence);
        integer(value.ros_stamp_ns);
        text(value.source_epoch);
        text(value.raw_gid);
        text(value.bridge_gid);
    }
};

struct Reader {
    const std::vector<std::uint8_t>& bytes;
    std::size_t offset = 0;

    void need(std::size_t count) const {
        if (count > bytes.size() - offset) {
            throw std::invalid_argument("truncated stable checkpoint");
        }
    }

    std::uint64_t integer(unsigned width = 8) {
        need(width);
        std::uint64_t value = 0;
        for (unsigned i = 0; i < width; ++i) {
            value |= static_cast<std::uint64_t>(bytes[offset++]) << (i * 8);
        }
        return value;
    }

    std::size_t count(std::size_t minimum_size) {
        const auto size = integer(4);
        if (size > (bytes.size() - offset) / minimum_size) {
            throw std::invalid_argument("checkpoint count exceeds its payload");
        }
        return static_cast<std::size_t>(size);
    }

    std::string text() {
        const auto size = count(1);
        const std::string result(bytes.begin() + offset, bytes.begin() + offset + size);
        offset += size;
        return result;
    }

    double real() {
        const auto bits = integer();
        double result;
        std::memcpy(&result, &bits, sizeof(result));
        if (!std::isfinite(result)) {
            throw std::invalid_argument("checkpoint coordinate is not finite");
        }
        return result;
    }

    std::int64_t coordinate() {
        const auto raw = integer();
        if (raw <= static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
            return static_cast<std::int64_t>(raw);
        }
        return -1 - static_cast<std::int64_t>(~raw);
    }

    Point point() { return {real(), real()}; }
    Cell cell() { return {coordinate(), coordinate()}; }

    std::vector<Point> points() {
        std::vector<Point> result;
        const auto size = count(16);
        result.reserve(size);
        for (std::size_t i = 0; i < size; ++i) {
            result.push_back(point());
        }
        return result;
    }

    GeometryScanKey key() {
        return {{text(), text(), integer(), integer()}, integer(), integer(), text(), text(), text()};
    }
};

using Pixels = std::vector<std::uint8_t>;

std::uint64_t raster_hash(const Pixels& cells, std::uint8_t projection = 0) {
    std::uint64_t hash = 14695981039346656037ull;
    if (projection) {
        hash = (hash ^ 5u) * 1099511628211ull;
        hash = (hash ^ projection) * 1099511628211ull;
    }
    for (auto cell : cells) hash = (hash ^ cell) * 1099511628211ull;
    return hash;
}

Pixels pack_layers(const Pixels& lidar, const Pixels& depth) {
    if (lidar.size() != depth.size()) throw std::invalid_argument("depth extent mismatch");
    Pixels packed(lidar.size());
    for (std::size_t i = 0; i < lidar.size(); ++i) {
        if (lidar[i] > 4 || depth[i] > 3) throw std::invalid_argument("invalid layer class");
        packed[i] = lidar[i] | (depth[i] << 4);
    }
    return packed;
}

void validate_layers(const StableCheckpoint& cut) {
    const auto& cells = cut.packed_cells;
    if (cut.format_version != 5) {
        if (!cells.empty() || cut.lidar_format) throw std::invalid_argument("unexpected depth layer");
        return;
    }
    const auto lo = cut.extent.lower, hi = cut.extent.upper;
    const auto width = static_cast<std::uint64_t>(hi.x) - lo.x;
    const auto height = static_cast<std::uint64_t>(hi.y) - lo.y;
    if ((cut.lidar_format != 3 && cut.lidar_format != 4)
        || hi.x <= lo.x || hi.y <= lo.y || width > cells.size() / height || width * height != cells.size()
        || std::any_of(cells.begin(), cells.end(), [](auto c) {
            return (c >> 4) > 3 || (c & 15) > 4 || (c & 15) == 3;
        }) || raster_hash(cells, cut.lidar_format) != cut.raster_checksum)
        throw std::invalid_argument("invalid stable dual-layer raster");
}

}  // namespace

StableCheckpoint bind_depth(StableCheckpoint cut, const Pixels& lidar, const Pixels& depth) {
    if (!cut.cell_format() || cut.resolution_m != .03 || raster_hash(lidar) != cut.raster_checksum)
        throw std::invalid_argument("depth requires matching lidar cut");
    cut.packed_cells = pack_layers(lidar, depth);
    cut.lidar_format = static_cast<std::uint8_t>(cut.format_version);
    cut.format_version = 5;
    cut.raster_checksum = raster_hash(cut.packed_cells, cut.lidar_format);
    validate_layers(cut);
    return cut;
}

std::pair<StableCheckpoint, Pixels> split_checkpoint(StableCheckpoint cut) {
    validate_layers(cut);
    if (cut.format_version != 5) throw std::invalid_argument("expected dual-layer cut");
    Pixels depth(cut.packed_cells.size());
    for (std::size_t i = 0; i < depth.size(); ++i) {
        depth[i] = cut.packed_cells[i] >> 4;
        cut.packed_cells[i] &= 15;
    }
    cut.raster_checksum = raster_hash(cut.packed_cells);
    cut.packed_cells.clear();
    cut.format_version = cut.lidar_format;
    cut.lidar_format = 0;
    return {std::move(cut), std::move(depth)};
}

std::vector<std::uint8_t> encode_checkpoint(const StableCheckpoint& checkpoint) {
    Writer out;
    out.bytes.insert(out.bytes.end(), magic.begin(), magic.end());
    if (checkpoint.format_version < 1 || checkpoint.format_version > version) {
        throw std::invalid_argument("unsupported checkpoint encoding version");
    }
    out.integer(checkpoint.format_version, 4);
    out.integer(0);  // Fill encoded length after writing all members.
    out.integer(checkpoint.graph.sequence);
    out.text(checkpoint.graph.reference_generation);
    out.text(checkpoint.graph.anchor_digest);
    const double resolution = checkpoint.cell_layout() ? .03 : free_cell_size_m;
    if (checkpoint.resolution_m != resolution) throw std::invalid_argument("checkpoint version/resolution mismatch");
    out.real(resolution);
    out.point(checkpoint.lattice_origin);
    out.cell(checkpoint.extent.lower);
    out.cell(checkpoint.extent.upper);
    out.integer(checkpoint.cut_revision);
    out.integer(checkpoint.evidence_revision);
    out.integer(checkpoint.support_high_water);
    out.integer(checkpoint.raster_checksum);
    out.count(checkpoint.graph.anchors.size());
    for (const auto& [id, pose] : checkpoint.graph.anchors) {
        out.text(id);
        out.point(pose.translation);
        out.real(pose.yaw);
    }
    out.count(checkpoint.supports.size());
    for (const auto& [id, support] : checkpoint.supports) {
        out.text(id);
        out.text(support.member.anchor_id);
        const auto& geometry = support.member.geometry;
        if (geometry.resolution_m != resolution) {
            throw std::invalid_argument("checkpoint support uses a different resolution");
        }
        out.count(geometry.local_cells.size());
        for (const auto cell : geometry.local_cells) {
            out.cell(cell);
        }
        out.points(geometry.local_endpoints);
        if (checkpoint.cell_layout()) {
            out.text(support.profile_id);
            out.text(support.evidence_digest);
            continue;
        }
        out.points(support.local_summary);
        out.key(support.first_key);
        out.key(support.last_key);
        out.text(support.profile_id);
        out.text(support.evidence_digest);
        out.integer(support.created_revision);
        out.integer(support.updated_revision);
    }
    out.count(checkpoint.free_tiles.size());
    for (const auto& tile : checkpoint.free_tiles) {
        out.text(tile.anchor_id);
        out.cell(tile.tile_index);
        out.bytes.insert(out.bytes.end(), tile.mask.begin(), tile.mask.end());
        if (checkpoint.cell_layout()) {
            if ((tile.layer != FreeLayer::measured && tile.layer != FreeLayer::inferred) || !tile.source.empty())
                throw std::invalid_argument("cell checkpoint requires source-free masks");
            out.integer(static_cast<std::uint8_t>(tile.layer), 1);
        } else if (checkpoint.format_version == 2) {
            out.integer(static_cast<std::uint8_t>(tile.layer), 1);
            // Empty is valid for legacy and measured, but Writer::text expects nonempty.
            out.count(tile.source.size());
            out.bytes.insert(out.bytes.end(), tile.source.begin(), tile.source.end());
        } else if (tile.layer != FreeLayer::legacy || !tile.source.empty()) {
            throw std::invalid_argument("v1 cannot encode classified evidence");
        }
    }
    if (checkpoint.format_version == 2) {
        out.count(checkpoint.inferred_rays.size());
        for (const auto& ray : checkpoint.inferred_rays) {
            out.text(ray.id);
            out.text(ray.anchor_id);
            out.point(ray.ray.origin);
            out.point(ray.ray.endpoint);
        }
    } else if (!checkpoint.inferred_rays.empty()) throw std::invalid_argument("cell/v1 cannot encode inferred rays");
    validate_layers(checkpoint);
    if (checkpoint.format_version == 5) out.integer(checkpoint.lidar_format, 1);
    out.bytes.insert(out.bytes.end(), checkpoint.packed_cells.begin(), checkpoint.packed_cells.end());
    for (unsigned i = 0; i < 8; ++i) {
        out.bytes[length_offset + i] = static_cast<std::uint8_t>(
            static_cast<std::uint64_t>(out.bytes.size()) >> (i * 8));
    }
    return std::move(out.bytes);
}

StableCheckpoint decode_checkpoint(const std::vector<std::uint8_t>& bytes) {
    Reader in{bytes};
    in.need(magic.size());
    if (!std::equal(magic.begin(), magic.end(), bytes.begin())) {
        throw std::invalid_argument("invalid stable checkpoint magic");
    }
    in.offset = magic.size();
    const auto saved_version = in.integer(4);
    if ((saved_version < 1 || saved_version > version) || in.integer() != bytes.size()) {
        throw std::invalid_argument("unsupported version or invalid checkpoint length");
    }
    StableCheckpoint checkpoint{};
    checkpoint.format_version = static_cast<std::uint32_t>(saved_version);
    checkpoint.graph.sequence = in.integer();
    checkpoint.graph.reference_generation = in.text();
    checkpoint.graph.anchor_digest = in.text();
    checkpoint.resolution_m = in.real();
    if (checkpoint.resolution_m != (checkpoint.cell_layout() ? .03 : free_cell_size_m)) {
        throw std::invalid_argument("checkpoint resolution is unsupported");
    }
    checkpoint.lattice_origin = in.point();
    checkpoint.extent = {in.cell(), in.cell()};
    checkpoint.cut_revision = in.integer();
    checkpoint.evidence_revision = in.integer();
    checkpoint.support_high_water = in.integer();
    checkpoint.raster_checksum = in.integer();

    const auto anchors = in.count(28);
    for (std::size_t i = 0; i < anchors; ++i) {
        auto id = in.text();
        const AnchorPose2D pose{in.point(), in.real()};
        if (!checkpoint.graph.anchors.emplace(std::move(id), pose).second) {
            throw std::invalid_argument("duplicate checkpoint anchor");
        }
    }
    const auto supports = in.count(64);
    for (std::size_t i = 0; i < supports; ++i) {
        auto id = in.text();
        auto anchor_id = in.text();
        SupportGeometry geometry{checkpoint.resolution_m, {}, {}};
        const auto cells = in.count(16);
        geometry.local_cells.reserve(cells);
        for (std::size_t j = 0; j < cells; ++j) {
            geometry.local_cells.push_back(in.cell());
        }
        geometry.local_endpoints = in.points();
        StableSupport support{};
        support.member = {std::move(anchor_id), std::move(geometry)};
        if (checkpoint.cell_layout()) {
            support.profile_id = in.text();
            support.evidence_digest = in.text();
        } else {
            //Compatible: old support provenance retains its exact byte layout.
            support.local_summary = in.points();
            support.first_key = in.key(); support.last_key = in.key();
            support.profile_id = in.text(); support.evidence_digest = in.text();
            support.created_revision = in.integer(); support.updated_revision = in.integer();
        }
        if (!checkpoint.supports.emplace(std::move(id), std::move(support)).second) {
            throw std::invalid_argument("duplicate checkpoint support");
        }
    }
    const auto tiles = in.count(4 + 16 + FreeMask{}.size());
    checkpoint.free_tiles.reserve(tiles);
    for (std::size_t i = 0; i < tiles; ++i) {
        RasterFreeTile tile{in.text(), in.cell(), {}};
        in.need(tile.mask.size());
        std::copy_n(bytes.begin() + in.offset, tile.mask.size(), tile.mask.begin());
        in.offset += tile.mask.size();
        if (saved_version >= 2) {
            const auto layer = in.integer(1);
            if (layer > static_cast<std::uint8_t>(FreeLayer::inferred)) throw std::invalid_argument("invalid free layer");
            tile.layer = static_cast<FreeLayer>(layer);
            if (checkpoint.cell_layout()) {
                if (tile.layer == FreeLayer::legacy) throw std::invalid_argument("unclassified cell mask");
            } else {
                const auto size = in.count(1);
                in.need(size);
                tile.source.assign(bytes.begin() + in.offset, bytes.begin() + in.offset + size);
                in.offset += size;
            }
        } //Compatible: v1 masks retain their unclassified legacy source.
        checkpoint.free_tiles.push_back(std::move(tile));
    }
    if (saved_version == 2) {
        const auto count = in.count(40);
        for (std::size_t i = 0; i < count; ++i) {
            checkpoint.inferred_rays.push_back({in.text(), in.text(), {in.point(), in.point()}});
        }
    }
    if (saved_version == 5) {
        checkpoint.lidar_format = static_cast<std::uint8_t>(in.integer(1));
        checkpoint.packed_cells.assign(bytes.begin() + in.offset, bytes.end());
        validate_layers(checkpoint);
        in.offset = bytes.size();
    }
    if (in.offset != bytes.size()) {
        throw std::invalid_argument("trailing bytes in stable checkpoint");
    }
    return checkpoint;
}

std::vector<std::uint8_t> encode_cell_display(const FixedGrid& grid, double resolution,
                                              std::uint64_t graph_sequence, const Pixels* depth) {
    const auto width = grid.extent.upper.x - grid.extent.lower.x;
    const auto height = grid.extent.upper.y - grid.extent.lower.y;
    if (resolution != .03 || !graph_sequence || !grid.version || width <= 0 || height <= 0
        || width > 65536 || height > 65536 || width > 1'048'576 / height
        || grid.pixels.size() != static_cast<std::size_t>(width * height)
        || std::any_of(grid.pixels.begin(), grid.pixels.end(), [](auto value) { return value > 4; }))
        throw std::invalid_argument("invalid private cell display");
    Writer out;
    constexpr std::string_view display_magic{"MVCELLS\0", 8};
    out.bytes.insert(out.bytes.end(), display_magic.begin(), display_magic.end());
    out.integer(depth ? 2 : 1, 4);
    out.integer(graph_sequence);
    out.integer(grid.version);
    out.integer(width, 4);
    out.integer(height, 4);
    out.real(resolution); out.point(grid.origin); out.real(0);
    if (depth) {
        const auto packed = pack_layers(grid.pixels, *depth);
        out.bytes.insert(out.bytes.end(), packed.begin(), packed.end());
    } else {
        //Compatible Schema 1 carries lidar classes alone.
        out.bytes.insert(out.bytes.end(), grid.pixels.begin(), grid.pixels.end());
    }
    return std::move(out.bytes);
}

}  // namespace minimal_vehicle::native
