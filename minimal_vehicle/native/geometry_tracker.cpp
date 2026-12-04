#include "geometry_tracker.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <iterator>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace minimal_vehicle::native {
namespace {

constexpr auto max_association_candidates = 8;
using TrackId = std::uint64_t;

bool nonblank(const std::string& value) {
    return value.find_first_not_of(" \t\r\n\v\f") != std::string::npos;
}

struct TimingLimits {
    std::uint64_t span;
    std::uint64_t gap;
};

TimingLimits validate_profile(const GeometryProfile& profile) {
    const std::array values{
        profile.range_sigma_m, profile.odom_translation_error_m, profile.odom_yaw_error_rad,
        profile.max_scan_distortion_m, profile.cluster_gap_m, profile.cluster_gap_per_m,
        profile.stable_residual_m, profile.motion_residual_m, profile.min_common_fraction,
        profile.min_span_s, profile.max_gap_s,
    };
    const double span = std::ceil(profile.min_span_s * 1e9);
    const double gap = std::floor(profile.max_gap_s * 1e9);
    if (!nonblank(profile.profile_id) || profile.profile_id.size() > 128
        || profile.evidence_digest.size() != 64
        || profile.evidence_digest.find_first_not_of("0123456789abcdef") != std::string::npos
        || !std::all_of(values.begin(), values.end(), [](double v) {
               return std::isfinite(v) && v >= 0.0;
           })
        || !(profile.min_common_fraction > 0.0 && profile.min_common_fraction <= 1.0)
        || !(profile.stable_residual_m > 0.0 && profile.stable_residual_m < profile.motion_residual_m)
        || profile.min_independent_frames < 2 || profile.min_span_s <= 0.0 || profile.max_gap_s <= 0.0
        || !(span < 0x1p64 && gap < 0x1p64)) {
        throw std::invalid_argument("invalid geometry profile");
    }
    return {static_cast<std::uint64_t>(span), static_cast<std::uint64_t>(gap)};
}

bool same_profile(const GeometryProfile& left, const GeometryProfile& right) {
    const auto parameters = [](const GeometryProfile& p) {
        return std::tie(p.profile_id, p.evidence_digest, p.range_sigma_m, p.odom_translation_error_m,
                        p.odom_yaw_error_rad, p.max_scan_distortion_m, p.cluster_gap_m,
                        p.cluster_gap_per_m, p.stable_residual_m, p.motion_residual_m,
                        p.min_common_fraction, p.min_independent_frames, p.min_span_s, p.max_gap_s);
    };
    return parameters(left) == parameters(right);
}

bool same_source(const ScanSource& left, const ScanSource& right) {
    //Compatible: ScanKey.source excludes source epoch and publisher GIDs.
    return std::tie(left.backend_boot, left.bridge_boot_id, left.capture_generation,
                    left.clock_generation)
        == std::tie(right.backend_boot, right.bridge_boot_id, right.capture_generation,
                    right.clock_generation);
}

double distance(Point a, Point b) {
    return std::hypot(a.x - b.x, a.y - b.y);
}

bool finite(Point point) {
    return std::isfinite(point.x) && std::isfinite(point.y);
}

struct Surface {
    std::vector<Point> samples;
    std::size_t count;
    Point center;
    double diameter;
    double error;
};

struct Cluster {
    std::vector<std::size_t> indices;
    std::vector<Point> points;
    Point lower{};
    Point upper{};
    double radius = 0.0;

    void append(const GeometryBeam& beam, Point endpoint, double range) {
        if (points.empty()) {
            lower = upper = endpoint;
        }
        lower = {std::min(lower.x, endpoint.x), std::min(lower.y, endpoint.y)};
        upper = {std::max(upper.x, endpoint.x), std::max(upper.y, endpoint.y)};
        radius = std::max(radius, range);
        indices.push_back(beam.index);
        points.push_back(endpoint);
    }

    Surface summarize(const GeometryProfile& profile, std::size_t sample_limit) const {
        constexpr double pi = 3.14159265358979323846;
        const double error = profile.range_sigma_m + profile.odom_translation_error_m
            + 2 * radius * std::sin(std::min(pi, profile.odom_yaw_error_rad) / 2)
            + profile.max_scan_distortion_m;
        const auto n = std::min(points.size(), sample_limit);
        Surface surface{{}, points.size(), {(lower.x + upper.x) / 2, (lower.y + upper.y) / 2},
                        distance(upper, lower), error};
        surface.samples.reserve(n);
        for (std::size_t i = 0; i < n; ++i) {
            const auto j = n == 1 ? 0 : i * (points.size() - 1) / (n - 1);
            surface.samples.push_back(points[j]);
        }
        return surface;
    }
};

std::optional<std::vector<Cluster>> collect_clusters(const GeometryScan& scan,
                                                     const GeometryProfile& profile,
                                                     std::size_t limit) {
    std::vector<Cluster> clusters;
    bool previous_hit = false;
    for (const auto& beam : scan.beams) {
        if (beam.kind != BeamKind::hit) {
            previous_hit = false;
            continue;
        }
        if (!beam.endpoint_odom || !finite(*beam.endpoint_odom) || !finite(beam.origin_odom)) {
            throw std::invalid_argument("invalid odom hit geometry");
        }
        const Point endpoint = *beam.endpoint_odom;
        const double range = distance(beam.origin_odom, endpoint);
        const double gap = profile.cluster_gap_m + profile.cluster_gap_per_m * range;
        if (!previous_hit || distance(clusters.back().points.back(), endpoint) > gap) {
            if (clusters.size() == limit) {
                return std::nullopt;
            }
            clusters.emplace_back();
        }
        clusters.back().append(beam, endpoint, range);
        previous_hit = true;
    }
    return clusters;
}

double nearest(Point point, const std::vector<Point>& surface) {
    double best = std::numeric_limits<double>::infinity();
    for (const Point candidate : surface) {
        best = std::min(best, distance(point, candidate));
    }
    return best;
}

double coverage(const std::vector<Point>& a, const std::vector<Point>& b, double tolerance) {
    const auto count = std::count_if(a.begin(), a.end(), [&](Point point) {
        return nearest(point, b) <= tolerance;
    });
    return static_cast<double>(count) / static_cast<double>(a.size());
}

struct DirectedDistance {
    double maximum;
    double mean;
};

DirectedDistance directed_distance(const std::vector<Point>& a, const std::vector<Point>& b) {
    double maximum = 0.0;
    double sum = 0.0;
    double correction = 0.0;
    for (const Point point : a) {
        const double delta = nearest(point, b);
        const double next = sum + delta;
        //Compatible: match the compensated sum used by the Python oracle.
        correction += sum >= delta ? (sum - next) + delta : (delta - next) + sum;
        sum = next;
        maximum = std::max(maximum, delta);
    }
    return {maximum, (sum + correction) / static_cast<double>(a.size())};
}

struct Residual {
    double common;
    double upper;
    double lower;
};

Residual residual(const Surface& a, const Surface& b, double tolerance) {
    if (std::min(a.samples.size(), b.samples.size()) < 2 || std::min(a.diameter, b.diameter) <= 0.0) {
        return {0.0, std::numeric_limits<double>::infinity(), 0.0};
    }
    auto shifted = b.samples;
    const Point delta{a.center.x - b.center.x, a.center.y - b.center.y};
    for (auto& point : shifted) {
        point.x += delta.x;
        point.y += delta.y;
    }
    const double count_fraction = static_cast<double>(std::min(a.count, b.count))
        / static_cast<double>(std::max(a.count, b.count));
    const double shape_fraction = std::min(a.diameter, b.diameter) / std::max(a.diameter, b.diameter);
    const double common = std::min({coverage(a.samples, shifted, tolerance),
                                    coverage(shifted, a.samples, tolerance), count_fraction,
                                    shape_fraction});
    // Shape alignment is for association only; compare original odom for motion.
    const auto forward = directed_distance(a.samples, b.samples);
    const auto reverse = directed_distance(b.samples, a.samples);
    const double error = a.error + b.error;
    return {common, std::max(forward.maximum, reverse.maximum) + error,
            std::max(0.0, std::min(forward.mean, reverse.mean) - error)};
}

struct Observation {
    std::shared_ptr<const GeometryScanKey> key;
    std::shared_ptr<const Surface> surface;
};

using Window = std::deque<Observation>;

struct Track {
    TrackId identity;
    Observation last;
    Window stable;
    Window motion;
    std::vector<std::string> supports;
    bool confirmed = false;
    std::shared_ptr<const Surface> baseline;
};

using Tracks = std::map<TrackId, Track>;

struct Match {
    TrackId identity = 0;
    std::size_t edges = 0;
};

struct Associations {
    std::vector<Match> forward;
    std::map<TrackId, std::size_t> reverse;
};

std::int64_t bin_coordinate(double value, double width) {
    const double scaled = std::floor(value / width);
    if (!(std::abs(scaled) < 0x1p62)) {
        throw std::out_of_range("geometry association bin is outside the supported range");
    }
    return static_cast<std::int64_t>(scaled);
}

std::optional<Associations> associate(const std::vector<Observation>& contours, const Tracks& tracks,
                                      const GeometryProfile& profile, std::size_t max_candidates) {
    double width = 0.0;
    for (const auto& contour : contours) {
        width = std::max(width, contour.surface->diameter);
    }
    for (const auto& entry : tracks) {
        width = std::max(width, entry.second.last.surface->diameter);
    }
    width += profile.motion_residual_m;
    const auto bin = [width](Point p) {
        return Cell{bin_coordinate(p.x, width), bin_coordinate(p.y, width)};
    };
    std::map<std::pair<std::int64_t, std::int64_t>, std::vector<TrackId>> bins;
    for (const auto& [identity, track] : tracks) {
        const auto cell = bin(track.last.surface->center);
        bins[{cell.x, cell.y}].push_back(identity);
    }
    Associations result{std::vector<Match>(contours.size()), {}};
    for (std::size_t i = 0; i < contours.size(); ++i) {
        const auto& surface = *contours[i].surface;
        const auto cell = bin(surface.center);
        std::array<TrackId, max_association_candidates> candidates;
        std::size_t count = 0;
        for (auto x = cell.x - 1; x <= cell.x + 1; ++x) {
            for (auto y = cell.y - 1; y <= cell.y + 1; ++y) {
                if (const auto found = bins.find({x, y}); found != bins.end()) {
                    for (const auto identity : found->second) {
                        if (count == max_candidates) {
                            return std::nullopt;  // Never truncate into a unique match.
                        }
                        candidates[count++] = identity;
                    }
                }
            }
        }
        for (std::size_t j = 0; j < count; ++j) {
            const auto identity = candidates[j];
            const auto& other = *tracks.at(identity).last.surface;
            if (distance(surface.center, other.center) <= width
                && residual(surface, other, profile.stable_residual_m).common
                    >= profile.min_common_fraction) {
                auto& match = result.forward[i];
                match.identity = identity;
                ++match.edges;
                ++result.reverse[identity];
            }
        }
    }
    return result;
}

bool window_complete(const Window& window, const GeometryProfile& profile, std::uint64_t span) {
    return window.size() >= profile.min_independent_frames
        && window.back().key->ros_stamp_ns - window.front().key->ros_stamp_ns >= span;
}

void append(Window& window, const Observation& frame, std::size_t limit) {
    window.push_back(frame);
    if (window.size() > limit) {
        window.pop_front();
    }
}

std::uint64_t increment(std::uint64_t& value) {
    if (value == std::numeric_limits<std::uint64_t>::max()) {
        throw std::overflow_error("geometry identity exhausted");
    }
    return ++value;
}

struct Previous {
    std::shared_ptr<const GeometryScanKey> key;
    std::string host_boot_id;
    std::string geometry_id;
    std::uint64_t sample_steady_ns;
    std::uint64_t received_steady_ns;
};

}  // namespace

struct GeometryTracker::State {
    explicit State(GeometryLimits value) : limits(value) {
        if (limits.max_frames < 1 || limits.max_frames > 8
            || limits.max_clusters < 1 || limits.max_clusters > 256
            || limits.max_tracks < 1 || limits.max_tracks > 256
            || limits.max_candidates < 1 || limits.max_candidates > max_association_candidates
            || limits.samples_per_contour < 2 || limits.samples_per_contour > 32) {
            throw std::invalid_argument("invalid geometry limits");
        }
    }

    bool advance(Track& track, const Observation& frame, Cluster& cluster,
                 const GeometryProfile& active_profile, std::uint64_t span,
                 GeometryEvidence& result) {
        double common = 1.0;
        double upper = 0.0;
        bool stable = true;
        const auto compare = [&](const Surface& reference) {
            const auto metric = residual(reference, *frame.surface, active_profile.stable_residual_m);
            common = std::min(common, metric.common);
            upper = std::max(upper, metric.upper);
            stable &= metric.common >= active_profile.min_common_fraction
                && metric.upper <= active_profile.stable_residual_m;
            return metric;
        };
        for (const auto& old : track.stable) {
            compare(*old.surface);
        }
        const auto bound = track.baseline ? std::optional{compare(*track.baseline)} : std::nullopt;
        if (stable) {
            append(track.stable, frame, limits.max_frames);
            track.motion.assign(1, frame);
        } else {
            track.stable.assign(1, frame);
            track.confirmed = false;
            append(track.motion, frame, limits.max_frames);
            if (window_complete(track.motion, active_profile, span)) {
                const auto motion = bound ? *bound : residual(*track.motion.front().surface,
                    *frame.surface, active_profile.stable_residual_m);
                if (motion.common >= active_profile.min_common_fraction
                    && motion.lower >= active_profile.motion_residual_m) {
                    if (!track.supports.empty()) {
                        result.moved_support_ids.insert(result.moved_support_ids.end(),
                            std::make_move_iterator(track.supports.begin()),
                            std::make_move_iterator(track.supports.end()));
                        track.supports.clear();
                        track.identity = increment(next_id);
                    }
                    track.baseline.reset();
                    track.motion.assign(1, frame);
                    track.stable.assign(1, frame);
                }
            }
        }
        track.last = frame;
        if (!(stable && window_complete(track.stable, active_profile, span))) {
            return false;
        }
        track.confirmed = true;
        result.stable.push_back({track.identity, std::move(cluster.indices), std::move(cluster.points),
                                 *track.stable.front().key, *frame.key, common, upper, track.supports});
        return true;
    }

    GeometryLimits limits;
    Tracks tracks;
    std::optional<Previous> previous;
    std::optional<GeometryProfile> profile;
    std::uint64_t next_id = 0;
    std::uint64_t revision = 0;
};

GeometryTracker::GeometryTracker(GeometryLimits limits) : state_(std::make_unique<State>(limits)) {}
GeometryTracker::GeometryTracker(const GeometryTracker& other)
    : state_(std::make_unique<State>(*other.state_)) {}
GeometryTracker::~GeometryTracker() = default;

void GeometryTracker::swap(GeometryTracker& other) noexcept {
    state_.swap(other.state_);
}

void GeometryTracker::reset() noexcept {
    state_->tracks.clear();
    state_->previous.reset();
    state_->profile.reset();
    // A delayed support bind cannot attach to a reused track ID.
}

std::vector<std::string> GeometryTracker::bound_support_ids() const {
    std::set<std::string> ids;
    for (const auto& entry : state_->tracks) {
        ids.insert(entry.second.supports.begin(), entry.second.supports.end());
    }
    return {ids.begin(), ids.end()};
}

void GeometryTracker::bind_support(TrackId local_track_id, const std::vector<std::string>& support_ids) {
    if (support_ids.size() > 2048 || !std::all_of(support_ids.begin(), support_ids.end(),
        [](const std::string& id) { return id.size() <= 128 && nonblank(id); })) {
        throw std::invalid_argument("invalid support binding");
    }
    const std::set<std::string> requested(support_ids.begin(), support_ids.end());
    if (requested.size() != support_ids.size()) {
        throw std::invalid_argument("invalid support binding");
    }
    auto& tracks = state_->tracks;
    const auto found = tracks.find(local_track_id);
    if (found == tracks.end() || !found->second.confirmed) {
        throw std::invalid_argument("binding requires a current stable contour");
    }
    for (const auto& [identity, track] : tracks) {
        if (identity != local_track_id && std::any_of(track.supports.begin(), track.supports.end(),
            [&](const std::string& id) { return requested.find(id) != requested.end(); })) {
            throw std::invalid_argument("support cannot belong to ambiguous local tracks");
        }
    }
    if (support_ids.empty()) {
        tracks.erase(found);
        return;
    }
    auto& track = found->second;
    track.supports = support_ids;
    if (!track.baseline) {
        track.baseline = track.last.surface;
    }
}

GeometryEvidence GeometryTracker::update(const GeometryScan& scan, const GeometryProfile* profile,
                                         std::uint64_t now_steady_ns, bool check_historical_deadline) {
    auto& current = *state_;
    const auto evidence = [&](GeometryStatus status) {
        return GeometryEvidence{scan.key, current.revision, status, {}, {}};
    };
    if (!profile) {
        reset();
        return evidence(GeometryStatus::profile_missing);
    }
    const auto timing = validate_profile(*profile);
    const auto intervals = current.limits.max_frames - 1;
    if (profile->min_independent_frames > current.limits.max_frames
        || timing.span / intervals + (timing.span % intervals != 0) > timing.gap) {
        reset();
        return evidence(GeometryStatus::profile_exceeds_capacity);
    }
    if (check_historical_deadline && now_steady_ns >= scan.valid_until_steady_ns) {
        reset();
        return evidence(GeometryStatus::expired);
    }
    if (const auto& before = current.previous; before
        && (!same_source(before->key->source, scan.key.source)
            || before->host_boot_id != scan.host_boot_id || before->geometry_id != scan.geometry_id
            || !same_profile(*profile, *current.profile))) {
        reset();
    }
    if (const auto& before = current.previous) {
        if (scan.key.ros_stamp_ns <= before->key->ros_stamp_ns
            || scan.sample_steady_ns <= before->sample_steady_ns
            || scan.received_steady_ns <= before->received_steady_ns) {
            return evidence(GeometryStatus::non_independent);
        }
        if (scan.key.ros_stamp_ns - before->key->ros_stamp_ns > timing.gap
            || scan.sample_steady_ns - before->sample_steady_ns > timing.gap) {
            current.tracks.clear();
        }
    }
    auto clusters = collect_clusters(scan, *profile, current.limits.max_clusters);
    const auto key = std::make_shared<const GeometryScanKey>(scan.key);
    Previous next_previous{key, scan.host_boot_id, scan.geometry_id, scan.sample_steady_ns,
                           scan.received_steady_ns};
    std::optional<GeometryProfile> next_profile;
    if (!current.profile) {
        next_profile = *profile;
    }
    auto next_revision = current.revision;
    increment(next_revision);
    const auto accepted = [&](GeometryStatus status) {
        return GeometryEvidence{scan.key, next_revision, status, {}, {}};
    };
    const auto publish = [&](GeometryEvidence result, Tracks next) {
        current.tracks = std::move(next);
        current.previous.emplace(std::move(next_previous));
        if (next_profile) {
            current.profile.emplace(std::move(*next_profile));
        }
        current.revision = next_revision;
        return result;
    };
    if (!clusters) {
        return publish(accepted(GeometryStatus::cluster_capacity), {});
    }
    if (clusters->size() > current.limits.max_tracks) {
        return publish(accepted(GeometryStatus::track_capacity), {});
    }
    std::vector<Observation> observations;
    observations.reserve(clusters->size());
    for (const auto& cluster : *clusters) {
        observations.push_back({key, std::make_shared<const Surface>(
            cluster.summarize(*profile, current.limits.samples_per_contour))});
    }
    const auto matches = associate(observations, current.tracks, *profile, current.limits.max_candidates);
    if (!matches) {
        return publish(accepted(GeometryStatus::candidate_capacity), {});
    }

    Tracks next;
    auto result = accepted(observations.empty() ? GeometryStatus::insufficient_or_ambiguous
                                                : GeometryStatus::ready);
    for (std::size_t i = 0; i < observations.size(); ++i) {
        const auto& frame = observations[i];
        const auto& match = matches->forward[i];
        if (match.edges == 1 && matches->reverse.at(match.identity) == 1) {
            auto track = current.tracks.at(match.identity);
            if (!current.advance(track, frame, (*clusters)[i], *profile, timing.span, result)) {
                result.status = GeometryStatus::insufficient_or_ambiguous;
            }
            next.emplace(track.identity, std::move(track));
        } else {
            const auto identity = increment(current.next_id);
            next.emplace(identity, Track{identity, frame, {frame}, {frame}, {}, false, {}});
            result.status = GeometryStatus::insufficient_or_ambiguous;
        }
    }
    return publish(std::move(result), std::move(next));
}

}  // namespace minimal_vehicle::native
