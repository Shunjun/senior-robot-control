#include "free_evidence.hpp"
#include "runtime_codec.hpp"

#include <algorithm>
#include <cmath>
#include <chrono>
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
    bool active = true;
};

// A frame keeps observations contiguous and resolves cells through small page
// indices. Ray traversal usually stays in one page for many consecutive cells.
template<class Hash>
class FrameCells {
    static constexpr std::uint32_t absent = std::numeric_limits<std::uint32_t>::max();
    struct Index {
        std::array<std::uint32_t, 1024> slots;
        Index() { slots.fill(absent); }
    };
    std::unordered_map<Cell, std::unique_ptr<Index>, Hash> pages_;
    std::vector<std::pair<Cell, FreeObservation>> values_;
    Cell cached_key_{};
    Index* cached_ = nullptr;
    std::size_t count_ = 0;

    static Cell key(Cell cell) noexcept {
        return {cell.x / 32 - (cell.x % 32 < 0), cell.y / 32 - (cell.y % 32 < 0)};
    }
    static std::size_t offset(Cell cell) noexcept {
        return (static_cast<std::uint64_t>(cell.y) & 31) * 32
            + (static_cast<std::uint64_t>(cell.x) & 31);
    }

public:
    void reserve(std::size_t count) { values_.reserve(count); }
    std::size_t size() const noexcept { return count_; }
    auto begin() const noexcept { return values_.begin(); }
    auto end() const noexcept { return values_.end(); }

    FreeObservation& operator[](Cell cell) {
        const auto page = key(cell);
        if (!cached_ || !(cached_key_ == page)) {
            auto& index = pages_[page];
            if (!index) index = std::make_unique<Index>();
            cached_ = index.get();
            cached_key_ = page;
        }
        auto& slot = cached_->slots[offset(cell)];
        if (slot == absent) {
            values_.emplace_back(cell, FreeObservation{});
            slot = static_cast<std::uint32_t>(values_.size() - 1);
            ++count_;
        }
        auto& value = values_[slot].second;
        if (!value.active) {
            value = {};
            ++count_;
        }
        return value;
    }

    void erase(Cell cell) noexcept {
        const auto found = pages_.find(key(cell));
        if (found == pages_.end()) return;
        const auto slot = found->second->slots[offset(cell)];
        if (slot != absent && values_[slot].second.active) {
            values_[slot].second.active = false;
            --count_;
        }
    }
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

FrameStatus detail::evidence_cells(const RaySegment& ray, double size, std::vector<Cell>& cells) {
    cells.clear();
    return trace_segment(ray, size, cells, true);
}

std::string detail::ray_identity(const RaySegment& ray) {
    const auto a = quantize(ray.origin, free_cell_size_m);
    const auto b = quantize(ray.endpoint, free_cell_size_m);
    if (!a || !b) throw std::invalid_argument("invalid inferred ray");
    return std::to_string(a->x) + "," + std::to_string(a->y) + ","
        + std::to_string(b->x) + "," + std::to_string(b->y);
}

namespace {
bool same_corridor(const RaySegment& ray, const RaySegment& hit) {
    const double dx = ray.endpoint.x - ray.origin.x, dy = ray.endpoint.y - ray.origin.y;
    const double length = std::hypot(dx, dy);
    if (length == 0) return false;
    const double ux = dx / length, uy = dy / length;
    const double hx = hit.endpoint.x - hit.origin.x, hy = hit.endpoint.y - hit.origin.y;
    const double roundoff = 64 * std::numeric_limits<double>::epsilon()
        * std::max({1.0, length, std::abs(ray.origin.x), std::abs(ray.origin.y),
                    std::abs(hit.origin.x), std::abs(hit.origin.y)});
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

std::optional<double> detail::occlusion_distance(const RaySegment& ray, const RaySegment& hit) {
    if (!same_corridor(ray, hit)) return std::nullopt;
    const double dx = ray.endpoint.x - ray.origin.x, dy = ray.endpoint.y - ray.origin.y;
    const double length = std::hypot(dx, dy);
    const double distance = ((hit.endpoint.x - ray.origin.x) * dx + (hit.endpoint.y - ray.origin.y) * dy) / length;
    if (distance <= length + 64 * std::numeric_limits<double>::epsilon() * std::max(1.0, length))
        return std::max(0.0, distance);
    return std::nullopt;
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

FreeEvidence::FreeEvidence(double resolution_m, Mode mode) : resolution_(resolution_m), mode_(mode) {
    if (!std::isfinite(resolution_) || resolution_ <= 0)
        throw std::invalid_argument("free evidence resolution must be positive and finite");
    //Compatible: v1/v2 ray-source owners keep the exact old lattice contract.
    if (mode_ == Mode::legacy_rays && resolution_ != free_cell_size_m)
        throw std::invalid_argument("legacy ray evidence requires its historical resolution");
}

Cell FreeEvidence::page_key(Cell cell) noexcept {
    constexpr std::int64_t side = 32;
    return {cell.x / side - (cell.x % side < 0), cell.y / side - (cell.y % side < 0)};
}

std::size_t FreeEvidence::ConfidencePage::offset(Cell cell) noexcept {
    return (static_cast<std::uint64_t>(cell.y) & 31) * 32
        + (static_cast<std::uint64_t>(cell.x) & 31);
}

const FreeEvidence::Confidence* FreeEvidence::ConfidencePage::find(Cell cell) const noexcept {
    const auto slot = index[offset(cell)];
    return slot == absent ? nullptr : &values[slot].second;
}

FreeEvidence::Confidence& FreeEvidence::ConfidencePage::at(Cell cell) {
    const auto slot = index[offset(cell)];
    if (slot == absent) throw std::logic_error("missing staged confidence");
    return values[slot].second;
}

void FreeEvidence::ConfidencePage::emplace(Cell cell, const Confidence& value) {
    auto& slot = index[offset(cell)];
    if (slot != absent) return;
    values.emplace_back(cell, value);
    slot = static_cast<std::uint16_t>(values.size() - 1);
}

const FreeEvidence::Confidence* FreeEvidence::confidence(Cell cell) const noexcept {
    const auto page = pages_.find(page_key(cell));
    if (page == pages_.end()) return nullptr;
    return page->second->find(cell);
}
FreeEvidence::Confidence& FreeEvidence::mutable_confidence(Cell cell) {
    return pages_.at(page_key(cell))->at(cell);
}

FreeEvidence::Pages FreeEvidence::stage_pages(const std::vector<Cell>& touched,
                                             const ConfidenceMap& added, bool retain) const {
    Pages result = retain ? pages_ : Pages{};
    std::unordered_set<Cell, CellHash> keys;
    keys.reserve(touched.size() / 64 + added.size() / 64 + 1);
    for (const auto cell : touched) keys.insert(page_key(cell));
    for (const auto& entry : added) keys.insert(page_key(entry.first));
    for (const auto key : keys) {
        auto found = result.find(key);
        auto page = found == result.end() ? std::make_shared<ConfidencePage>()
                                         : std::make_shared<ConfidencePage>(*found->second);
        if (found == result.end()) result.emplace(key, std::move(page));
        else found->second = std::move(page);
    }
    for (const auto& [cell, value] : added) {
        result.at(page_key(cell))->emplace(cell, value);
    }
    return result;
}

void FreeEvidence::revoke_inferred(const std::vector<Cell>& cells) {
    std::vector<Cell> touched;
    for (const auto cell : cells) {
        const auto value = confidence(cell);
        if (value && (value->no_return.count || value->no_return.last_stamp)) touched.push_back(cell);
    }
    if (touched.empty()) return;
    auto staged = stage_pages(touched, {}, true);
    pages_.swap(staged);
    for (const auto cell : touched) mutable_confidence(cell).no_return = {};
}

FreeUpdate FreeEvidence::update(const FreeFrame& frame, const InitialBelief& initial_belief,
                                FreeFrameTiming* timing) {
    using Clock = std::chrono::steady_clock;
    auto stage = timing ? Clock::now() : Clock::time_point{};
    if (timing) *timing = {};
    const auto mark = [&](double FreeFrameTiming::*field) {
        if (!timing) return;
        const auto end = Clock::now();
        timing->*field = std::chrono::duration<double, std::milli>(end - stage).count();
        stage = end;
    };
    const bool same_scope = scope_ && *scope_ == frame.scope;
    if (same_scope && frame.ros_stamp_ns <= last_ros_stamp_ns_) {
        return {FrameStatus::repeated_or_older, {}};
    }

    FrameCells<CellHash> free;
    std::unordered_set<Cell, CellHash> hits;
    std::size_t bound = 0;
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
    const auto trace = [&](const RaySegment& ray) {
        const auto start = timing ? Clock::now() : Clock::time_point{};
        const auto status = trace_segment(ray, resolution_, segment, true);
        if (timing) {
            timing->trace_ms += std::chrono::duration<double, std::milli>(Clock::now() - start).count();
        }
        return status;
    };
    for (const auto& hit : frame.hits) {
        const auto status = trace(hit);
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
    if (mode_ == Mode::legacy_rays) clear_paths.reserve(frame.clears.size());
    for (const auto& clear : frame.clears) {
        const auto status = trace(clear);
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
        // Cell evidence consumes the observations above directly. Retain the
        // traversal buffer for the next ray instead of allocating every path.
        if (mode_ == Mode::legacy_rays) clear_paths.push_back(std::move(segment));
    }
    for (Cell cell : frame.protected_cells) hits.insert(cell);
    for (Cell cell : hits) {
        free.erase(cell);
    }
    if (hits.size() + free.size() > max_confidence_cells) {
        return {FrameStatus::confidence_capacity, {}};
    }
    mark(&FreeFrameTiming::aggregate_ms);
    if (timing) timing->aggregate_ms -= timing->trace_ms;

    const auto new_cell = [&](Cell cell) { return confidence(cell) == nullptr; };
    const auto added = same_scope
        ? std::count_if(hits.begin(), hits.end(), new_cell)
            + std::count_if(free.begin(), free.end(), [&](const auto& entry) {
                return entry.second.active && new_cell(entry.first);
            })
        : hits.size() + free.size();
    if ((same_scope ? cell_count_ : 0) + added > max_confidence_cells) {
        return {FrameStatus::confidence_capacity, {}};
    }

    // Stage new entries and all potentially allocating work before updating
    // existing confidence. The caller's prior lookup can throw.
    ConfidenceMap pending;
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
            if (entry.second.active) add_prior(entry.first);
        }
    }
    mark(&FreeFrameTiming::prior_ms);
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
            observation.cells.erase(std::remove_if(observation.cells.begin(), observation.cells.end(), [&](Cell cell) {
                return hits.find(cell) != hits.end();
            }), observation.cells.end());
            result.inferred.push_back(std::move(observation));
        }
    }
    std::vector<Cell> touched;
    touched.reserve(hits.size() + free.size());
    for (const auto cell : hits) touched.push_back(cell);
    for (const auto& entry : free) {
        if (entry.second.active) touched.push_back(entry.first);
    }
    auto next_pages = stage_pages(touched, pending, same_scope);
    auto next_scope = frame.scope;
    pages_.swap(next_pages);
    cell_count_ = (same_scope ? cell_count_ : 0) + added;
    scope_.emplace(std::move(next_scope));
    mark(&FreeFrameTiming::stage_ms);

    for (Cell cell : hits) {
        auto& confidence = mutable_confidence(cell);
        if (mode_ == Mode::cells) confidence.no_return = {};
        confidence.count = 0;
        confidence.first_free_ns.reset();
        confidence.belief = std::min(belief_max, confidence.belief + hit_weight);
    }
    const auto now = frame.sample_steady_ns;
    for (const auto& [cell, observation] : free) {
        if (!observation.active) continue;
        auto& confidence = mutable_confidence(cell);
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
    mark(&FreeFrameTiming::write_ms);
    for (auto& observation : result.inferred) {
        observation.cells.erase(std::remove_if(observation.cells.begin(), observation.cells.end(), [&](Cell cell) {
            const auto found = confidence(cell);
            return !found || found->no_return.count != clear_count
                || found->no_return.last_stamp != frame.ros_stamp_ns;
        }), observation.cells.end());
    }
    last_ros_stamp_ns_ = frame.ros_stamp_ns;
    rays_.swap(next_rays);
    mark(&FreeFrameTiming::finish_ms);
    return result;
}

std::vector<std::uint8_t> FreeEvidence::encode_runtime(std::size_t max_bytes) const {
    //Compatible: the private page layout retains the historical wire representation.
    ConfidenceMap cells;
    cells.reserve(cell_count_);
    for (const auto& [key, page] : pages_) {
        (void)key;
        cells.insert(page->values.begin(), page->values.end());
    }
    return runtime::encode("MVFREERT", max_bytes, [&](auto& archive) {
        archive(mode_, resolution_, scope_, last_ros_stamp_ns_, cells, rays_);
    });
}

FreeEvidence FreeEvidence::restore_runtime(const std::vector<std::uint8_t>& bytes, std::size_t max_bytes) {
    FreeEvidence result;
    ConfidenceMap cells;
    runtime::decode(bytes, "MVFREERT", max_bytes, [&](auto& archive) {
        archive(result.mode_, result.resolution_, result.scope_, result.last_ros_stamp_ns_, cells, result.rays_);
    });
    if ((result.mode_ != Mode::legacy_rays && result.mode_ != Mode::cells) || result.resolution_ <= 0
        || cells.size() > max_confidence_cells || result.rays_.size() > max_confidence_cells
        || (!result.scope_ && (!cells.empty() || !result.rays_.empty())))
        throw std::invalid_argument("invalid free runtime state");
    for (const auto& [cell, value] : cells) {
        (void)cell;
        if (value.belief < belief_min || value.belief > belief_max || value.count > clear_count
            || value.no_return.count > clear_count || value.no_return.last_stamp > result.last_ros_stamp_ns_
            || value.radius < 0)
            throw std::invalid_argument("invalid free confidence runtime");
    }
    for (const auto& [id, value] : result.rays_) {
        if (value.run.count > clear_count || value.run.last_stamp > result.last_ros_stamp_ns_
            || id != value.geometry_id + ":" + detail::ray_identity(value.ray))
            throw std::invalid_argument("invalid free ray runtime");
    }
    result.pages_ = result.stage_pages({}, cells, false);
    result.cell_count_ = cells.size();
    return result;
}

}  // namespace minimal_vehicle::native
