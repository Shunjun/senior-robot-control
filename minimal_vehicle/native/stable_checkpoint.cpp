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
constexpr std::uint32_t version = 3;
constexpr std::size_t length_offset = 12;
static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559);

struct Writer {
    std::vector<std::uint8_t> bytes;

    // 按指定宽度从低字节到高字节追加整数。
    void integer(std::uint64_t value, unsigned width = 8) {
        for (unsigned i = 0; i < width; ++i) {
            bytes.push_back(static_cast<std::uint8_t>(value >> (i * 8)));
        }
    }

    // 检查数量能用四字节表示后写入。
    void count(std::size_t size) {
        if (size > std::numeric_limits<std::uint32_t>::max()) {
            throw std::length_error("checkpoint list exceeds its encoded width");
        }
        integer(size, 4);
    }

    // 在字符串原文前写入字节数。
    void text(const std::string& value) {
        count(value.size());
        bytes.insert(bytes.end(), value.begin(), value.end());
    }

    // 检查浮点数有限后写入其双精度位模式。
    void real(double value) {
        if (!std::isfinite(value)) {
            throw std::invalid_argument("checkpoint coordinate is not finite");
        }
        std::uint64_t bits;
        std::memcpy(&bits, &value, sizeof(bits));
        integer(bits);
    }

    // 依次写入平面点的横纵坐标。
    void point(Point value) { real(value.x); real(value.y); }
    // 将两个有符号单元索引按无符号位模式保存。
    void cell(Cell value) {
        integer(static_cast<std::uint64_t>(value.x));
        integer(static_cast<std::uint64_t>(value.y));
    }

    // 先写点数再按顺序编码各点。
    void points(const std::vector<Point>& values) {
        count(values.size());
        for (const auto value : values) {
            point(value);
        }
    }

    // 编码扫描的来源、时序和发布者身份。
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

    // 读取前确认剩余字节足够，截断时立即报错。
    void need(std::size_t count) const {
        if (count > bytes.size() - offset) {
            throw std::invalid_argument("truncated stable checkpoint");
        }
    }

    // 逐字节拼出小端整数并移动读取位置。
    std::uint64_t integer(unsigned width = 8) {
        need(width);
        std::uint64_t value = 0;
        for (unsigned i = 0; i < width; ++i) {
            value |= static_cast<std::uint64_t>(bytes[offset++]) << (i * 8);
        }
        return value;
    }

    // 结合元素最小宽度检查声明数量能否装入剩余数据。
    std::size_t count(std::size_t minimum_size) {
        const auto size = integer(4);
        if (size > (bytes.size() - offset) / minimum_size) {
            throw std::invalid_argument("checkpoint count exceeds its payload");
        }
        return static_cast<std::size_t>(size);
    }

    // 按长度提取字符串并跳过已消费字节。
    std::string text() {
        const auto size = count(1);
        const std::string result(bytes.begin() + offset, bytes.begin() + offset + size);
        offset += size;
        return result;
    }

    // 按位还原双精度数并拒绝非有限值。
    double real() {
        const auto bits = integer();
        double result;
        std::memcpy(&result, &bits, sizeof(result));
        if (!std::isfinite(result)) {
            throw std::invalid_argument("checkpoint coordinate is not finite");
        }
        return result;
    }

    // 从无符号位模式还原带符号的晶格坐标。
    std::int64_t coordinate() {
        const auto raw = integer();
        if (raw <= static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
            return static_cast<std::int64_t>(raw);
        }
        return -1 - static_cast<std::int64_t>(~raw);
    }

    // 连续读取两个实数还原平面点。
    Point point() { return {real(), real()}; }
    // 读取两轴整数坐标组成单元索引。
    Cell cell() { return {coordinate(), coordinate()}; }

    // 按每点十六字节核对数量再解码点集。
    std::vector<Point> points() {
        std::vector<Point> result;
        const auto size = count(16);
        result.reserve(size);
        for (std::size_t i = 0; i < size; ++i) {
            result.push_back(point());
        }
        return result;
    }

    // 按写入顺序重建扫描来源、序号和时间等键字段。
    GeometryScanKey key() {
        return {{text(), text(), integer(), integer()}, integer(), integer(), text(), text(), text()};
    }
};

}  // namespace

// 按版本写入图、网格、支撑和空闲证据，保留各版本特有字段。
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
    const double resolution = checkpoint.format_version == 3 ? .03 : free_cell_size_m;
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
        if (checkpoint.format_version == 3) {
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
        if (checkpoint.format_version == 3) {
            if ((tile.layer != FreeLayer::measured && tile.layer != FreeLayer::inferred) || !tile.source.empty())
                throw std::invalid_argument("v3 requires source-free cell masks");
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
    for (unsigned i = 0; i < 8; ++i) {
        out.bytes[length_offset + i] = static_cast<std::uint8_t>(
            static_cast<std::uint64_t>(out.bytes.size()) >> (i * 8));
    }
    return std::move(out.bytes);
}

// 校验格式标识和版本，按数量恢复锚点与证据并拒绝多余数据。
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
    if (checkpoint.resolution_m != (saved_version == 3 ? .03 : free_cell_size_m)) {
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
        if (saved_version == 3) {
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
            if (saved_version == 3) {
                if (tile.layer == FreeLayer::legacy) throw std::invalid_argument("v3 unclassified free mask");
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
    if (in.offset != bytes.size()) {
        throw std::invalid_argument("trailing bytes in stable checkpoint");
    }
    return checkpoint;
}

// 核对三厘米分辨率、版本、尺寸及像素范围后编码私有显示帧。
std::vector<std::uint8_t> encode_cell_display(const FixedGrid& grid, double resolution, std::uint64_t graph_sequence) {
    const auto width = grid.extent.upper.x - grid.extent.lower.x;
    const auto height = grid.extent.upper.y - grid.extent.lower.y;
    if (resolution != .03 || !graph_sequence || !grid.version || width <= 0 || height <= 0
        || width > 65536 || height > 65536 || width > 1'048'576 / height
        || grid.pixels.size() != static_cast<std::size_t>(width * height)
        // 识别超出五态范围的显示值。
        || std::any_of(grid.pixels.begin(), grid.pixels.end(), [](auto value) { return value > 4; }))
        throw std::invalid_argument("invalid private cell display");
    Writer out;
    constexpr std::string_view display_magic{"MVCELLS\0", 8};
    out.bytes.insert(out.bytes.end(), display_magic.begin(), display_magic.end());
    out.integer(1, 4);
    out.integer(graph_sequence);
    out.integer(grid.version);
    out.integer(width, 4);
    out.integer(height, 4);
    out.real(resolution); out.point(grid.origin); out.real(0);
    out.bytes.insert(out.bytes.end(), grid.pixels.begin(), grid.pixels.end());
    return std::move(out.bytes);
}

}  // namespace minimal_vehicle::native
