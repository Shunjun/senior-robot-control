#include "free_evidence.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <stdexcept>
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
};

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

FrameStatus detail::segment_cells(const RaySegment& ray, double size, std::vector<Cell>& cells) {
    cells.clear();
    return trace_segment(ray, size, cells, false);
}

bool operator==(const AnchorScope& left, const AnchorScope& right) noexcept {
    return left.source.backend_boot == right.source.backend_boot
        && left.source.bridge_boot_id == right.source.bridge_boot_id
        && left.source.capture_generation == right.source.capture_generation
        && left.source.clock_generation == right.source.clock_generation
        && left.reference_generation == right.reference_generation
        && left.anchor_digest == right.anchor_digest
        && left.anchor_id == right.anchor_id;
}

std::size_t FreeEvidence::CellHash::operator()(Cell cell) const noexcept {
    const auto x = std::hash<std::int64_t>{}(cell.x);
    const auto y = std::hash<std::int64_t>{}(cell.y);
    return x ^ (y + 0x9e3779b9 + (x << 6) + (x >> 2));
}

FreeUpdate FreeEvidence::update(const FreeFrame& frame, const InitialBelief& initial_belief) {
    const bool same_scope = scope_ && *scope_ == frame.scope;
    if (same_scope && frame.ros_stamp_ns <= last_ros_stamp_ns_) {
        return {FrameStatus::repeated_or_older, {}};
    }

    std::unordered_map<Cell, FreeObservation, CellHash> free;
    std::unordered_set<Cell, CellHash> hits;
    std::vector<Cell> segment;
    for (const auto& hit : frame.hits) {
        const auto status = trace_segment(hit, free_cell_size_m, segment, true);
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
    for (const auto& clear : frame.clears) {
        const auto status = trace_segment(clear, free_cell_size_m, segment, true);
        if (status != FrameStatus::applied) {
            return {status, {}};
        }
        for (Cell cell : segment) {
            free[cell].no_return = true;
        }
        if (free.size() > max_confidence_cells) {
            return {FrameStatus::scan_capacity, {}};
        }
    }
    for (Cell cell : hits) {
        free.erase(cell);
    }
    if (hits.size() + free.size() > max_confidence_cells) {
        return {FrameStatus::confidence_capacity, {}};
    }

    const auto new_cell = [&](Cell cell) { return cells_.find(cell) == cells_.end(); };
    const auto added = same_scope
        ? std::count_if(hits.begin(), hits.end(), new_cell)
            + std::count_if(free.begin(), free.end(), [&](const auto& entry) { return new_cell(entry.first); })
        : hits.size() + free.size();
    if ((same_scope ? cells_.size() : 0) + added > max_confidence_cells) {
        return {FrameStatus::confidence_capacity, {}};
    }

    // Stage new entries and all potentially allocating work before updating
    // existing confidence. The caller's prior lookup can throw.
    decltype(cells_) pending;
    pending.reserve(added);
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
            run.count = run.last_stamp == last_ros_stamp_ns_ ? std::min(run.count + 1, clear_count) : 1;
            run.last_stamp = frame.ros_stamp_ns;
            no_return_confirmed = run.count == clear_count;
            if (no_return_confirmed) {
                result.qualified.push_back(cell);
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
        if (!no_return_confirmed && confidence.count == clear_count && now >= first
            && now - first >= clear_span_ns
            && confidence.belief <= free_belief) {
            result.qualified.push_back(cell);
        }
    }
    last_ros_stamp_ns_ = frame.ros_stamp_ns;
    return result;
}

}  // namespace minimal_vehicle::native
