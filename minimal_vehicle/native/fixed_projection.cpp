#include "fixed_projection.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>

namespace minimal_vehicle::native {
namespace {

constexpr std::int64_t max_projected_cells = 1'048'576;
constexpr double coverage_tolerance = 1e-12;

struct CellOrder {
    // 按横坐标优先的顺序去重投影单元。
    bool operator()(Cell left, Cell right) const noexcept {
        return left.x < right.x || (left.x == right.x && left.y < right.y);
    }
};

// 排除非有限或非正的单元边长。
void validate_resolution(double resolution) {
    if (!(std::isfinite(resolution) && resolution > 0.0)) {
        throw std::invalid_argument("projection resolution must be positive and finite");
    }
}

// 先限制可精确表示的坐标范围，再向下取整。
std::int64_t floor_coordinate(double value) {
    constexpr double limit = 0x1p52;
    if (!(std::abs(value) < limit)) {
        throw std::out_of_range("projection coordinate exceeds the binary64 lattice range");
    }
    return static_cast<std::int64_t>(std::floor(value));
}

// 分离原点的整数格与小数偏移，计算相对晶格索引。
std::int64_t lattice_axis(double value, double origin, double resolution) {
    const double scaled_origin = origin / resolution;
    const auto lower = floor_coordinate(scaled_origin);
    const double remainder = scaled_origin - static_cast<double>(lower);
    //Compatible: Python round() chooses the even integer at exact half ties.
    const auto integral = lower + (remainder > 0.5 || (remainder == 0.5 && lower % 2 != 0));
    const double fraction = scaled_origin - static_cast<double>(integral);
    return floor_coordinate(value / resolution - fraction) - integral;
}

struct Transform {
    // 校验有限位姿并预计算正余弦。
    explicit Transform(AnchorPose2D pose)
        : translation(pose.translation), cosine(std::cos(pose.yaw)), sine(std::sin(pose.yaw)) {
        if (!std::isfinite(translation.x) || !std::isfinite(translation.y)
            || !std::isfinite(cosine) || !std::isfinite(sine)) {
            throw std::invalid_argument("projection pose must be finite");
        }
    }

    // 把锚点局部点旋转平移至世界坐标。
    Point apply(Point point) const {
        return {translation.x + cosine * point.x - sine * point.y,
                translation.y + sine * point.x + cosine * point.y};
    }

    // 消去位姿的平移与旋转以恢复局部坐标。
    Point inverse(Point point) const {
        const double x = point.x - translation.x;
        const double y = point.y - translation.y;
        return {cosine * x + sine * y, -sine * x + cosine * y};
    }

    Point translation;
    double cosine;
    double sine;
};

using Quad = std::array<Point, 4>;

// 由左下角和边长依次生成正方形四角。
Quad corners(Point lower, double size) {
    const auto [x, y] = lower;
    return {{{x, y}, {x + size, y}, {x + size, y + size}, {x, y + size}}};
}

// 把局部单元的四个顶点变换到目标平面。
Quad quad(Cell cell, double size, const Transform& pose) {
    auto points = corners({static_cast<double>(cell.x) * size,
                           static_cast<double>(cell.y) * size}, size);
    for (auto& point : points) {
        point = pose.apply(point);
    }
    return points;
}

struct ClipPolygon {
    // Each plane emits at most n + floor(n/2) vertices even with duplicate
    // boundary points. Four clips starting at four vertices reach at most 19.
    std::array<Point, 19> points;
    std::size_t size = 0;
};

// 沿指定轴的半平面裁剪多边形，跨界时插入交点。
void clip(const ClipPolygon& polygon, ClipPolygon& result, bool x_axis, double edge, bool lower) {
    result.size = 0;
    if (polygon.size == 0) {
        return;
    }
    // 选取本次裁剪使用的坐标分量。
    const auto axis = [=](Point point) { return x_axis ? point.x : point.y; };
    // 按上界或下界判断顶点是否保留。
    const auto inside = [=](Point point) {
        return lower ? axis(point) >= edge : axis(point) <= edge;
    };
    auto previous = polygon.points[polygon.size - 1];
    bool before = inside(previous);
    for (std::size_t i = 0; i < polygon.size; ++i) {
        const auto current = polygon.points[i];
        const bool after = inside(current);
        if (after != before) {
            const double fraction = (edge - axis(previous)) / (axis(current) - axis(previous));
            result.points[result.size++] = {previous.x + fraction * (current.x - previous.x),
                                            previous.y + fraction * (current.y - previous.y)};
        }
        if (after) {
            result.points[result.size++] = current;
        }
        previous = current;
        before = after;
    }
}

// 沿目标格四边裁剪后用补偿求和计算相交面积。
double area_in(const Quad& points, Point lower, double size) {
    ClipPolygon polygon;
    ClipPolygon scratch;
    std::copy(points.begin(), points.end(), polygon.points.begin());
    polygon.size = points.size();
    clip(polygon, scratch, true, lower.x, true);
    clip(scratch, polygon, true, lower.x + size, false);
    clip(polygon, scratch, false, lower.y, true);
    clip(scratch, polygon, false, lower.y + size, false);
    if (polygon.size == 0) {
        return 0.0;
    }
    for (std::size_t i = 0; i < polygon.size; ++i) {
        auto& point = polygon.points[i];
        point.x -= lower.x;
        point.y -= lower.y;
    }
    //Compatible: match the binary64 compensated sum used by the replay oracle.
    double sum = 0.0;
    double correction = 0.0;
    for (std::size_t i = 0; i < polygon.size; ++i) {
        const Point a = polygon.points[i];
        const Point b = polygon.points[(i + 1) % polygon.size];
        const double term = a.x * b.y - a.y * b.x;
        const double next = sum + term;
        correction += std::abs(sum) >= std::abs(term) ? (sum - next) + term : (term - next) + sum;
        sum = next;
    }
    return std::abs(sum + correction) * 0.5;
}

// 从目标格索引反算世界坐标下的起始角点。
Point target_corner(Point origin, double size, Cell cell) {
    return {origin.x + static_cast<double>(cell.x) * size,
            origin.y + static_cast<double>(cell.y) * size};
}

// 扫描四边形包围盒，仅对相交面积超过容差的单元调用访问器。
template<class Observe>
void visit_candidates(const FixedProjection& raster, Point origin, double size,
                      const Quad& points, Observe observe) {
    auto min = points.front();
    auto max = points.front();
    for (const auto point : points) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
            throw std::out_of_range("transformed quad is not finite");
        }
        min = {std::min(min.x, point.x), std::min(min.y, point.y)};
        max = {std::max(max.x, point.x), std::max(max.y, point.y)};
    }
    const Cell lo = raster.cell_at(min);
    const Cell hi = raster.cell_at(max);
    const auto width = hi.x - lo.x + 1;
    const auto height = hi.y - lo.y + 1;
    if (width > max_projected_cells / height) {
        throw std::length_error("fixed_capacity: projected region");
    }
    for (auto y = lo.y; y <= hi.y; ++y) {
        for (auto x = lo.x; x <= hi.x; ++x) {
            const Cell cell{x, y};
            const auto area = area_in(points, target_corner(origin, size, cell), size);
            if (area > size * size * coverage_tolerance) {
                observe(cell, area);
            }
        }
    }
}

// 核对瓦片索引范围后换算起始局部单元。
Cell tile_base(Cell index) {
    constexpr auto min = std::numeric_limits<std::int32_t>::min();
    constexpr auto max = std::numeric_limits<std::int32_t>::max();
    if (index.x < min || index.x > max || index.y < min || index.y > max) {
        throw std::out_of_range("free tile index must be int32");
    }
    return {index.x * free_tile_side, index.y * free_tile_side};
}

// 从压缩掩码取出指定单元的激活位。
bool active_bit(const FreeTileGeometry& tile, std::size_t bit) {
    return (tile.active_mask[bit / 8] & (1u << (bit % 8))) != 0;
}

// 将目标格角点反投影并检查源瓦片覆盖情况。
bool covers_corners(const FreeTileGeometry& tile, Cell base, const Transform& pose,
                    Point lower, double size) {
    const auto center = Point{lower.x + size * 0.5, lower.y + size * 0.5};
    for (const Point point : corners(lower, size)) {
        const auto local = pose.inverse({point.x + (center.x - point.x) * coverage_tolerance,
                                         point.y + (center.y - point.y) * coverage_tolerance});
        const auto x = floor_coordinate(local.x / tile.resolution_m) - base.x;
        const auto y = floor_coordinate(local.y / tile.resolution_m) - base.y;
        if (x < 0 || x >= free_tile_side || y < 0 || y >= free_tile_side
            || !active_bit(tile, static_cast<std::size_t>(y * free_tile_side + x))) {
            return false;
        }
    }
    return true;
}

}  // namespace

// 校验分辨率、原点及晶格坐标的可表示性。
FixedProjection::FixedProjection(double resolution_m, Point lattice_origin)
    : resolution_(resolution_m), origin_(lattice_origin) {
    validate_resolution(resolution_);
    if (!(std::isfinite(resolution_ * resolution_) && resolution_ * resolution_ > 0.0)) {
        throw std::invalid_argument("projection target area must be representable");
    }
    cell_at(origin_);
}

// 逐轴将世界点映射到固定晶格。
Cell FixedProjection::cell_at(Point world) const {
    return {lattice_axis(world.x, origin_.x, resolution_),
            lattice_axis(world.y, origin_.y, resolution_)};
}

// 汇总支撑面重叠格和端点所在格，去重并限制投影规模。
std::vector<Cell> FixedProjection::support_projection(
    const SupportGeometry& support, AnchorPose2D pose) const {
    validate_resolution(support.resolution_m);
    const Transform transform(pose);
    std::set<Cell, CellOrder> occupied;
    // 插入目标格并检查唯一单元数上限。
    const auto add = [&](Cell cell) {
        occupied.insert(cell);
        if (occupied.size() > max_projected_cells) {
            throw std::length_error("fixed_capacity: occupied projection");
        }
    };
    for (const Cell local : support.local_cells) {
        visit_candidates(*this, origin_, resolution_, quad(local, support.resolution_m, transform),
                         // 把满足面积要求的相交格加入支撑集合。
                         [&](Cell cell, double) { add(cell); });
    }
    for (const Point endpoint : support.local_endpoints) {
        add(cell_at(transform.apply(endpoint)));
    }
    return {occupied.begin(), occupied.end()};
}

// 逐位投影活动格，记录局部重叠关系，仅接受面积和角点均满足覆盖要求的空闲格。
FreeTileProjection FixedProjection::free_projection(const FreeTileGeometry& tile,
                                                     AnchorPose2D pose) const {
    validate_resolution(tile.resolution_m);
    const Transform transform(pose);
    const auto base = tile_base(tile.tile_index);
    FreeTileProjection result;
    std::map<Cell, double, CellOrder> areas;
    for (int bit = 0; bit < free_tile_side * free_tile_side; ++bit) {
        if (!active_bit(tile, static_cast<std::size_t>(bit))) {
            continue;
        }
        const Cell local{base.x + bit % free_tile_side, base.y + bit / free_tile_side};
        visit_candidates(*this, origin_, resolution_, quad(local, tile.resolution_m, transform),
                         // 累计目标格覆盖面积并记录来源格。
                         [&](Cell cell, double area) {
                             areas[cell] += area;
                             result.overlaps.push_back({cell, local});
                         });
    }
    const double area_of_cell = resolution_ * resolution_;
    for (const auto& [cell, area] : areas) {
        if (std::abs(area - area_of_cell) <= area_of_cell * coverage_tolerance
            && covers_corners(tile, base, transform, target_corner(origin_, resolution_, cell),
                              resolution_)) {
            result.free.push_back(cell);
        }
    }
    return result;
}

}  // namespace minimal_vehicle::native
