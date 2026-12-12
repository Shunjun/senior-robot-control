#include "free_evidence.hpp"
#include "runtime_codec.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <stdexcept>
#include <map>
#include <unordered_set>

namespace minimal_vehicle::native {
namespace {

constexpr std::int64_t max_ray_distance = 8190;
constexpr std::size_t max_ray_cells = 8192;
constexpr std::size_t max_confidence_cells = 100000;
constexpr unsigned clear_count = 3;
constexpr std::uint64_t clear_span_ns = 1'000'000'000;
constexpr double hit_weight = 1.0;
constexpr double free_weight = 1.0;
constexpr double free_belief = -1.0;
constexpr double belief_min = -5.0;
constexpr double belief_max = 5.0;

struct FreeObservation {
    bool measured = false;
    bool no_return = false;
    Point direction{};
    double radius = 0;
    bool direction_conflict = false;
};

// 按单元边长向下量化坐标，超出表示范围时返回空值。
std::optional<Cell> quantize(Point point, double size) {
    const double x = std::floor(point.x / size);
    const double y = std::floor(point.y / size);
    // Keep lattice coordinates and the boundary increments representable.
    constexpr double limit = 0x1p52;
    if (!(std::abs(x) < limit && std::abs(y) < limit)) {
        return std::nullopt;
    }
    return Cell{static_cast<std::int64_t>(x), static_cast<std::int64_t>(y)};
}

struct Axis {
    int step;
    double next_crossing;
    double crossing_delta;
};

// 计算单轴步进方向、首次越界位置和后续交点间隔。
Axis traversal_axis(double origin, double endpoint, std::int64_t cell, double size) {
    const double delta = endpoint - origin;
    const double infinity = std::numeric_limits<double>::infinity();
    if (delta == 0.0) {
        return {0, infinity, infinity};
    }
    const int step = delta > 0 ? 1 : -1;
    const auto boundary = static_cast<double>(cell + (step > 0)) * size;
    return {step, (boundary - origin) / delta, std::abs(size / delta)};
}

// 检查射线与容量，逐格遍历，证据路径越过终点时限制已完成轴并重算。
FrameStatus trace_segment(
    const RaySegment& ray, double size, std::vector<Cell>& cells, bool stop_at_endpoint) {
    if (!std::isfinite(size) || size <= 0.0) {
        return FrameStatus::invalid_ray;
    }
    const auto origin = quantize(ray.origin, size);
    const auto end = quantize(ray.endpoint, size);
    if (!origin || !end) {
        return FrameStatus::invalid_ray;
    }
    const auto distance = std::abs(end->x - origin->x) + std::abs(end->y - origin->y);
    if (distance > max_ray_distance) {
        return FrameStatus::ray_capacity;
    }
    // 选择下一条相交网格线，恰经角点时两轴同时前进。
    auto walk = [&](bool clamp_at_end) {
        cells.clear();
        auto current = *origin;
        auto x = traversal_axis(ray.origin.x, ray.endpoint.x, current.x, size);
        auto y = traversal_axis(ray.origin.y, ray.endpoint.y, current.y, size);
        cells.push_back(current);
        //Compatible: retain Python's exact tie step and Manhattan-distance guard.
        for (std::int64_t step = 0; !(current == *end) && step < distance + 2; ++step) {
            if (clamp_at_end && current.x == end->x) {
                x.next_crossing = std::numeric_limits<double>::infinity();
            }
            if (clamp_at_end && current.y == end->y) {
                y.next_crossing = std::numeric_limits<double>::infinity();
            }
            const bool move_x = !(y.next_crossing < x.next_crossing);
            const bool move_y = !(x.next_crossing < y.next_crossing);
            if (move_x) {
                current.x += x.step;
                x.next_crossing += x.crossing_delta;
            }
            if (move_y) {
                current.y += y.step;
                y.next_crossing += y.crossing_delta;
            }
            cells.push_back(current);
        }
    };
    walk(false);
    if (cells.size() > max_ray_cells) {
        cells.clear();
        return FrameStatus::ray_capacity;
    }
    // Preserve the raw DDA above. For evidence, a mixed-direction spanning
    // ray can cross the other side of a hit exactly on a grid corner.
    // A finished axis cannot contribute additional crossings on that ray.
    if (stop_at_endpoint && !(cells.back() == *end)) {
        walk(true);
        if (!(cells.back() == *end)) {
            cells.clear();
            return FrameStatus::invalid_ray;
        }
    }
    return FrameStatus::applied;
}

}  // namespace

// 清空输出并按原始网格遍历规则列出沿途单元。
FrameStatus detail::segment_cells(const RaySegment& ray, double size, std::vector<Cell>& cells) {
    cells.clear();
    return trace_segment(ray, size, cells, false);
}

// 生成终点受限的证据路径，避免越过命中格。
FrameStatus detail::evidence_cells(const RaySegment& ray, double size, std::vector<Cell>& cells) {
    cells.clear();
    return trace_segment(ray, size, cells, true);
}

// 以量化后的起终格构造射线身份。
std::string detail::ray_identity(const RaySegment& ray) {
    const auto a = quantize(ray.origin, free_cell_size_m);
    const auto b = quantize(ray.endpoint, free_cell_size_m);
    if (!a || !b) throw std::invalid_argument("invalid inferred ray");
    return std::to_string(a->x) + "," + std::to_string(a->y) + ","
        + std::to_string(b->x) + "," + std::to_string(b->y);
}

namespace {
// 结合横向偏差、方向及投影范围判断两条射线是否同路。
bool same_corridor(const RaySegment& ray, const RaySegment& hit) {
    const double dx = ray.endpoint.x - ray.origin.x, dy = ray.endpoint.y - ray.origin.y;
    const double length = std::hypot(dx, dy);
    if (length == 0) return false;
    const double ux = dx / length, uy = dy / length;
    const double hx = hit.endpoint.x - hit.origin.x, hy = hit.endpoint.y - hit.origin.y;
    const double roundoff = 64 * std::numeric_limits<double>::epsilon()
        * std::max({1.0, length, std::abs(ray.origin.x), std::abs(ray.origin.y),
                    std::abs(hit.origin.x), std::abs(hit.origin.y)});
    // 计算点到射线所在直线的有符号横向偏移。
    const auto cross = [&](Point point) {
        return (point.x - ray.origin.x) * uy - (point.y - ray.origin.y) * ux;
    };
    const double distance = (hit.endpoint.x - ray.origin.x) * ux + (hit.endpoint.y - ray.origin.y) * uy;
    // Match the same raster-width corridor, including SDK sub-cell alignment
    // corrections. Check the extrapolated direction as well as the hit, so a
    // crossing beam cannot erase an independent observation of the suffix.
    const double tolerance = free_cell_size_m / 2 + roundoff;
    const double hit_length = std::hypot(hx, hy);
    if (hit_length == 0) return false;
    const double start = (hit.origin.x - ray.origin.x) * ux + (hit.origin.y - ray.origin.y) * uy;
    return std::abs(cross(hit.origin)) <= tolerance && std::abs(cross(hit.endpoint)) <= tolerance
        && std::abs(hx * uy - hy * ux) * length / hit_length <= tolerance
        && hx * ux + hy * uy > 0 && distance >= -roundoff && start <= length + roundoff;
}
}  // namespace

// 仅对同路命中计算其沿推断射线的遮挡距离。
std::optional<double> detail::occlusion_distance(const RaySegment& ray, const RaySegment& hit) {
    if (!same_corridor(ray, hit)) return std::nullopt;
    const double dx = ray.endpoint.x - ray.origin.x, dy = ray.endpoint.y - ray.origin.y;
    const double length = std::hypot(dx, dy);
    const double distance = ((hit.endpoint.x - ray.origin.x) * dx + (hit.endpoint.y - ray.origin.y) * dy) / length;
    if (distance <= length + 64 * std::numeric_limits<double>::epsilon() * std::max(1.0, length))
        return std::max(0.0, distance);
    return std::nullopt;
}

// 逐项比较采集来源、参考代次和锚点身份。
bool operator==(const AnchorScope& left, const AnchorScope& right) noexcept {
    return left.source.backend_boot == right.source.backend_boot
        && left.source.bridge_boot_id == right.source.bridge_boot_id
        && left.source.capture_generation == right.source.capture_generation
        && left.source.clock_generation == right.source.clock_generation
        && left.reference_generation == right.reference_generation
        && left.anchor_digest == right.anchor_digest
        && left.anchor_id == right.anchor_id;
}

// 组合两轴哈希以索引单元置信记录。
std::size_t FreeEvidence::CellHash::operator()(Cell cell) const noexcept {
    const auto x = std::hash<std::int64_t>{}(cell.x);
    const auto y = std::hash<std::int64_t>{}(cell.y);
    return x ^ (y + 0x9e3779b9 + (x << 6) + (x >> 2));
}

// 校验分辨率，历史射线模式限定为原有格宽。
FreeEvidence::FreeEvidence(double resolution_m, Mode mode) : resolution_(resolution_m), mode_(mode) {
    if (!std::isfinite(resolution_) || resolution_ <= 0)
        throw std::invalid_argument("free evidence resolution must be positive and finite");
    //Compatible: v1/v2 ray-source owners keep the exact old lattice contract.
    if (mode_ == Mode::legacy_rays && resolution_ != free_cell_size_m)
        throw std::invalid_argument("legacy ray evidence requires its historical resolution");
}

// 清除指定格的无回波连续计数，使其重新积累证据。
void FreeEvidence::revoke_inferred(const std::vector<Cell>& cells) noexcept {
    for (const auto cell : cells) {
        if (auto found = cells_.find(cell); found != cells_.end()) found->second.no_return = {};
    }
}

// 检查作用域、时序和容量，区分命中与无回波，按连续次数、跨度和置信度筛选空闲格。
FreeUpdate FreeEvidence::update(const FreeFrame& frame, const InitialBelief& initial_belief) {
    const bool same_scope = scope_ && *scope_ == frame.scope;
    if (same_scope && frame.ros_stamp_ns <= last_ros_stamp_ns_) {
        return {FrameStatus::repeated_or_older, {}};
    }

    std::unordered_map<Cell, FreeObservation, CellHash> free;
    std::unordered_set<Cell, CellHash> hits;
    std::size_t bound = 0;
    // 预估单条射线跨格步数并计入扫描预算。
    const auto budget = [&](const RaySegment& ray) {
        const double steps = std::ceil(std::abs(ray.endpoint.x - ray.origin.x) / resolution_)
            + std::ceil(std::abs(ray.endpoint.y - ray.origin.y) / resolution_) + 1;
        const auto remaining = max_confidence_cells + 1 - bound;
        bound += std::isfinite(steps) && steps >= 0 && steps < static_cast<double>(remaining)
            ? static_cast<std::size_t>(steps) : remaining;
    };
    // Allocation only: the L1 cell bound never accepts/rejects a ray. Keep
    // all tracing, hit precedence and confidence qualification below intact.
    for (const auto& ray : frame.hits) {
        budget(ray);
        if (bound == max_confidence_cells + 1) break;
    }
    for (const auto& ray : frame.clears) {
        if (bound == max_confidence_cells + 1) break;
        budget(ray);
    }
    if (bound) free.reserve(bound);
    if (!frame.hits.empty()) hits.reserve(std::min(frame.hits.size(), max_confidence_cells + 1));
    std::vector<Cell> segment;
    for (const auto& hit : frame.hits) {
        const auto status = trace_segment(hit, resolution_, segment, true);
        if (status != FrameStatus::applied) {
            return {status, {}};
        }
        for (auto cell = segment.begin(); cell != segment.end() - 1; ++cell) {
            free[*cell].measured = true;
        }
        if (free.size() > max_confidence_cells) {
            return {FrameStatus::scan_capacity, {}};
        }
        if (hits.size() <= max_confidence_cells) {
            hits.insert(segment.back());
        }
    }
    std::vector<std::vector<Cell>> clear_paths;
    clear_paths.reserve(frame.clears.size());
    for (const auto& clear : frame.clears) {
        const auto status = trace_segment(clear, resolution_, segment, true);
        if (status != FrameStatus::applied) {
            return {status, {}};
        }
        const double length = std::hypot(clear.endpoint.x - clear.origin.x, clear.endpoint.y - clear.origin.y);
        const Point direction = length > 0 ? Point{(clear.endpoint.x - clear.origin.x) / length,
                                                   (clear.endpoint.y - clear.origin.y) / length} : Point{};
        for (Cell cell : segment) {
            auto& observation = free[cell];
            if (mode_ == Mode::cells) {
                const double radius = std::hypot((cell.x + .5) * resolution_ - clear.origin.x,
                                                  (cell.y + .5) * resolution_ - clear.origin.y);
                if (observation.no_return
                    && std::hypot(direction.x - observation.direction.x, direction.y - observation.direction.y)
                        * std::max(radius, observation.radius) > resolution_ / 2)
                    observation.direction_conflict = true;
                observation.direction = direction;
                observation.radius = radius;
            }
            observation.no_return = true;
        }
        if (free.size() > max_confidence_cells) {
            return {FrameStatus::scan_capacity, {}};
        }
        clear_paths.push_back(std::move(segment));
    }
    for (Cell cell : hits) {
        free.erase(cell);
    }
    if (hits.size() + free.size() > max_confidence_cells) {
        return {FrameStatus::confidence_capacity, {}};
    }

    // 判断当前置信表是否缺少该单元。
    const auto new_cell = [&](Cell cell) { return cells_.find(cell) == cells_.end(); };
    const auto added = same_scope
        ? std::count_if(hits.begin(), hits.end(), new_cell)
            // 统计空闲观测中需要新建记录的单元。
            + std::count_if(free.begin(), free.end(), [&](const auto& entry) { return new_cell(entry.first); })
        : hits.size() + free.size();
    if ((same_scope ? cells_.size() : 0) + added > max_confidence_cells) {
        return {FrameStatus::confidence_capacity, {}};
    }

    // Stage new entries and all potentially allocating work before updating
    // existing confidence. The caller's prior lookup can throw.
    decltype(cells_) pending;
    pending.reserve(added);
    // 作用域改变或首次见到单元时加载先验，暂存本帧更新。
    const auto add_prior = [&](Cell cell) {
        if (!same_scope || new_cell(cell)) {
            const double belief = initial_belief(frame.scope, cell);
            if (!std::isfinite(belief)) {
                throw std::invalid_argument("initial free-evidence belief must be finite");
            }
            pending.emplace(cell, Confidence{belief, 0, std::nullopt});
        }
    };
    if (added != 0) {
        for (Cell cell : hits) {
            add_prior(cell);
        }
        for (const auto& entry : free) {
            add_prior(entry.first);
        }
    }
    FreeUpdate result{FrameStatus::applied, {}};
    result.qualified.reserve(free.size());
    result.measured.reserve(free.size());
    result.inferred_cells.reserve(mode_ == Mode::cells ? free.size() : 0);
    // Stage only this frame's ray runs. Missing rays cannot borrow a different
    // observation's qualified cells to restore a previously revoked suffix.
    decltype(rays_) next_rays;
    for (std::size_t index = 0; mode_ == Mode::legacy_rays && index < frame.clears.size(); ++index) {
        const auto& ray = frame.clears[index];
        auto ray_id = detail::ray_identity(ray);
        const auto id = frame.geometry_id + ":" + ray_id;
        if (next_rays.find(id) != next_rays.end()) continue;
        NoReturnRun run{};
        if (same_scope) {
            const auto prior = rays_.find(id);
            if (prior != rays_.end()) run = prior->second.run;
            else {
                for (const auto& [previous_id, previous] : rays_) {
                    if (previous.geometry_id == frame.geometry_id && same_corridor(previous.ray, ray)
                        && previous.run.count > run.count) run = previous.run;
                }
            }
        }
        run.count = run.last_stamp == last_ros_stamp_ns_ ? std::min(run.count + 1, clear_count) : 1;
        run.last_stamp = frame.ros_stamp_ns;
        // 检查命中是否遮挡当前无回波路径。
        if (std::any_of(frame.hits.begin(), frame.hits.end(), [&](const auto& hit) {
                return detail::occlusion_distance(ray, hit).has_value();
            })) run.count = 0;
        next_rays.emplace(id, RayConfidence{ray, run, frame.geometry_id});
        if (run.count == clear_count) {
            FreeUpdate::Inferred observation{ray, std::move(clear_paths[index]), std::move(ray_id)};
            observation.path_digest = 14695981039346656037ull;
            for (const auto cell : observation.cells) {
                for (const auto axis : {cell.x, cell.y}) {
                    const auto bits = static_cast<std::uint64_t>(axis);
                    for (unsigned shift = 0; shift < 64; shift += 8) {
                        observation.path_digest = (observation.path_digest ^ ((bits >> shift) & 255)) * 1099511628211ull;
                    }
                }
            }
            // 移除本帧已被实际回波命中的推断格。
            observation.cells.erase(std::remove_if(observation.cells.begin(), observation.cells.end(), [&](Cell cell) {
                return hits.find(cell) != hits.end();
            }), observation.cells.end());
            result.inferred.push_back(std::move(observation));
        }
    }
    if (same_scope) {
        if (added != 0) {
            cells_.reserve(cells_.size() + added);
            cells_.merge(pending);
        }
    } else {
        auto next_scope = frame.scope;
        cells_.swap(pending);
        scope_.emplace(std::move(next_scope));
    }

    for (Cell cell : hits) {
        auto& confidence = cells_.find(cell)->second;
        if (mode_ == Mode::cells) confidence.no_return = {};
        confidence.count = 0;
        confidence.first_free_ns.reset();
        confidence.belief = std::min(belief_max, confidence.belief + hit_weight);
    }
    const auto now = frame.sample_steady_ns;
    for (const auto& [cell, observation] : free) {
        auto& confidence = cells_.find(cell)->second;
        bool no_return_confirmed = false;
        if (observation.no_return) {
            // Observations of other cells cannot bridge a missing frame for this one.
            auto& run = confidence.no_return;
            const bool same_direction = mode_ == Mode::legacy_rays
                || std::hypot(observation.direction.x - confidence.direction.x,
                              observation.direction.y - confidence.direction.y)
                    * std::max(observation.radius, confidence.radius) <= resolution_ / 2;
            run.count = observation.direction_conflict ? 0
                : run.last_stamp == last_ros_stamp_ns_ && same_direction ? std::min(run.count + 1, clear_count) : 1;
            run.last_stamp = frame.ros_stamp_ns;
            confidence.direction = observation.direction;
            confidence.radius = observation.radius;
            no_return_confirmed = run.count == clear_count;
            if (no_return_confirmed) {
                result.qualified.push_back(cell);
                if (mode_ == Mode::cells) result.inferred_cells.push_back(cell);
            }
        }
        if (!observation.measured) {
            continue;
        }
        if (!confidence.first_free_ns) {
            confidence.first_free_ns = now;
        }
        if (confidence.count < clear_count) {
            ++confidence.count;
        }
        confidence.belief = std::max(belief_min, confidence.belief - free_weight);
        const auto first = *confidence.first_free_ns;
        if (confidence.count == clear_count && now >= first
            && now - first >= clear_span_ns
            && confidence.belief <= free_belief) {
            result.measured.push_back(cell);
            if (!no_return_confirmed) result.qualified.push_back(cell);
        }
    }
    for (auto& observation : result.inferred) {
        // 剔除本帧未满足连续无回波要求的单元。
        observation.cells.erase(std::remove_if(observation.cells.begin(), observation.cells.end(), [&](Cell cell) {
            const auto found = cells_.find(cell);
            return found == cells_.end() || found->second.no_return.count != clear_count
                || found->second.no_return.last_stamp != frame.ros_stamp_ns;
        }), observation.cells.end());
    }
    last_ros_stamp_ns_ = frame.ros_stamp_ns;
    rays_.swap(next_rays);
    return result;
}

// 在大小限制内冻结空闲置信和射线历史。
std::vector<std::uint8_t> FreeEvidence::encode_runtime(std::size_t max_bytes) const {
    // 按序写入模式、格宽、作用域、时间与两张历史表。
    return runtime::encode("MVFREERT",max_bytes,[&](auto& archive) {
        archive(mode_,resolution_,scope_,last_ros_stamp_ns_,cells_,rays_);
    });
}
// 恢复空闲状态并校验模式、分辨率及历史规模。
FreeEvidence FreeEvidence::restore_runtime(const std::vector<std::uint8_t>& bytes,std::size_t max_bytes) {
    FreeEvidence result;
    // 将归档字段读回新实例，保留原有观测进度。
    runtime::decode(bytes,"MVFREERT",max_bytes,[&](auto& archive) {
        archive(result.mode_,result.resolution_,result.scope_,result.last_ros_stamp_ns_,result.cells_,result.rays_);
    });
    if((result.mode_!=Mode::legacy_rays && result.mode_!=Mode::cells) || result.resolution_<=0
        || result.cells_.size()>max_confidence_cells || result.rays_.size()>max_confidence_cells
        || (!result.scope_ && (!result.cells_.empty() || !result.rays_.empty())))
        throw std::invalid_argument("invalid free runtime state");
    for(const auto& [cell,value]:result.cells_) {
        (void)cell;
        if(value.belief<belief_min || value.belief>belief_max || value.count>clear_count
            || value.no_return.count>clear_count || value.no_return.last_stamp>result.last_ros_stamp_ns_ || value.radius<0)
            throw std::invalid_argument("invalid free confidence runtime");
    }
    for(const auto& [id,value]:result.rays_) {
        if(value.run.count>clear_count || value.run.last_stamp>result.last_ros_stamp_ns_
            || id!=value.geometry_id+":"+detail::ray_identity(value.ray))
            throw std::invalid_argument("invalid free ray runtime");
    }
    return result;
}

}  // namespace minimal_vehicle::native
