#include "geometry_tracker.hpp"
#include "runtime_codec.hpp"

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

std::uint64_t validate_profile(const GeometryProfile& profile) {
    const std::array values{
        profile.range_sigma_m, profile.odom_translation_error_m, profile.odom_yaw_error_rad,
        profile.max_scan_distortion_m, profile.cluster_gap_m, profile.cluster_gap_per_m,
        profile.stable_residual_m, profile.motion_residual_m, profile.min_common_fraction,
        profile.min_span_s,
    };
    const double span = std::ceil(profile.min_span_s * 1e9);
    if (!nonblank(profile.profile_id) || profile.profile_id.size() > 128
        || profile.evidence_digest.size() != 64
        || profile.evidence_digest.find_first_not_of("0123456789abcdef") != std::string::npos
        || !std::all_of(values.begin(), values.end(), [](double v) {
               return std::isfinite(v) && v >= 0.0;
           })
        || !(profile.min_common_fraction > 0.0 && profile.min_common_fraction <= 1.0)
        || !(profile.stable_residual_m > 0.0 && profile.stable_residual_m < profile.motion_residual_m)
        || profile.min_independent_frames < 2 || profile.min_span_s <= 0.0
        || !(span < 0x1p64)) {
        throw std::invalid_argument("invalid geometry profile");
    }
    return static_cast<std::uint64_t>(span);
}

bool same_profile(const GeometryProfile& left, const GeometryProfile& right) {
    const auto parameters = [](const GeometryProfile& p) {
        return std::tie(p.profile_id, p.evidence_digest, p.range_sigma_m, p.odom_translation_error_m,
                        p.odom_yaw_error_rad, p.max_scan_distortion_m, p.cluster_gap_m,
                        p.cluster_gap_per_m, p.stable_residual_m, p.motion_residual_m,
                        p.min_common_fraction, p.min_independent_frames, p.min_span_s);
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
    template<class A> void runtime_fields(A& a) { a(samples,count,center,diameter,error); }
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
    template<class A> void runtime_fields(A& a) { a(indices,points,lower,upper,radius); }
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
    std::shared_ptr<const Cluster> contour{};
    std::shared_ptr<const std::vector<GeometryBeam>> beams{};
    std::shared_ptr<const Cluster> untrimmed{};
    template<class A> void runtime_fields(A& a) { a(key,surface,contour,beams,untrimmed); }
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
    Window visible{};
    std::shared_ptr<const Observation> partial_confirmation{};
    std::shared_ptr<const Observation> partial_baseline{};
    template<class A> void runtime_fields(A& a) { a(identity,last,stable,motion,supports,confirmed,baseline,visible,partial_confirmation,partial_baseline); }
};

using Tracks = std::map<TrackId, Track>;

struct Match {
    TrackId identity = 0;
    std::size_t edges = 0;
};

struct Associations {
    std::vector<Match> forward;
    std::map<TrackId, std::size_t> reverse;

    void add(std::size_t index, TrackId id) {
        forward[index].identity = id;
        ++forward[index].edges;
        ++reverse[id];
    }
};

struct ShapeEdge {
    std::size_t index;
    TrackId id;
};

// Only separate shapes whose full odom projections cannot even touch
// within the motion and measurement envelope. The centre displacement
// supplies a separating axis, never a ranking among competing matches.
bool separated(const Observation& a, const Observation& b, const GeometryProfile& profile) {
    if (!a.untrimmed || !b.untrimmed) return false;
    const double margin = profile.motion_residual_m + a.surface->error + b.surface->error;
    const auto origin = a.surface->center;
    const Point axis{b.surface->center.x - origin.x, b.surface->center.y - origin.y};
    const double length = std::hypot(axis.x, axis.y);
    if (length <= margin) return false;
    const auto project = [&](Point p) {
        return ((p.x - origin.x) * axis.x + (p.y - origin.y) * axis.y) / length;
    };
    double end = -std::numeric_limits<double>::infinity();
    for (auto p : a.untrimmed->points) end = std::max(end, project(p));
    return std::all_of(b.untrimmed->points.begin(), b.untrimmed->points.end(),
                       [&](Point p) { return project(p) - end > margin; });
}

bool directly_overlaps(const Observation& a, const Observation& b, const GeometryProfile& profile) {
    if (!a.untrimmed || !b.untrimmed) return false;
    const double tolerance = profile.stable_residual_m - a.surface->error - b.surface->error;
    const auto covered = [tolerance](const auto& from, const auto& to) {
        for (std::size_t i = 0; i < from.size(); ++i) {
            if (i < to.size() && distance(from[i], to[i]) <= tolerance) continue;
            if (nearest(from[i], to) > tolerance) return false;
        }
        return true;
    };
    return covered(a.untrimmed->points, b.untrimmed->points) &&
           covered(b.untrimmed->points, a.untrimmed->points);
}

// A remote shape edge can be discarded only when BOTH ends already
// have reciprocal, unique, fully observed stationary partners. Otherwise
// preserve it for motion tracking and split/merge ambiguity detection.
void resolve_stationary_pairs(Associations& matches, const std::vector<ShapeEdge>& remote,
                              const std::vector<Observation>& contours, const Tracks& tracks,
                              const GeometryProfile& profile) {
    std::vector<bool> stationary_now(contours.size());
    std::set<TrackId> stationary_before;
    for (std::size_t i = 0; i < matches.forward.size(); ++i) {
        const auto& match = matches.forward[i];
        if (match.edges != 1 || matches.reverse.at(match.identity) != 1) continue;
        const auto& track = tracks.at(match.identity);
        // advance() restarts the motion window at one on a stable frame.
        // A pending motion sequence must retain every competing edge.
        if (track.motion.size() == 1 && directly_overlaps(contours[i], track.last, profile)) {
            stationary_now[i] = true;
            stationary_before.insert(match.identity);
        }
    }
    for (const auto& edge : remote) {
        if (!stationary_now[edge.index] || !stationary_before.count(edge.id))
            matches.add(edge.index, edge.id);
    }
}

std::int64_t bin_coordinate(double value, double width) {
    const double scaled = std::floor(value / width);
    if (!(std::abs(scaled) < 0x1p62)) {
        throw std::out_of_range("geometry association bin is outside the supported range");
    }
    return static_cast<std::int64_t>(scaled);
}

std::optional<Associations> associate(const std::vector<Observation>& contours, const Tracks& tracks,
                                      const GeometryProfile& profile, std::size_t max_candidates,
                                      GeometryAssociation association) {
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
    std::vector<ShapeEdge> remote;
    for (std::size_t i = 0; i < contours.size(); ++i) {
        const auto& surface = *contours[i].surface;
        const auto cell = bin(surface.center);
        std::array<TrackId, max_association_candidates> candidates;
        std::size_t count = 0;
        for (auto x = cell.x - 1; x <= cell.x + 1; ++x) {
            for (auto y = cell.y - 1; y <= cell.y + 1; ++y) {
                if (const auto found = bins.find({x, y}); found != bins.end()) {
                    for (const auto identity : found->second) {
                        const auto& other = *tracks.at(identity).last.surface;
                        // residual.common cannot exceed either fraction. Reject
                        // impossible matches before charging the bounded list;
                        // retain every possible edge for bidirectional ambiguity.
                        if (distance(surface.center, other.center) > width
                            || std::min(surface.samples.size(), other.samples.size()) < 2
                            || std::min(surface.diameter, other.diameter) <= 0.0
                            || static_cast<double>(std::min(surface.count, other.count))
                                / static_cast<double>(std::max(surface.count, other.count))
                                < profile.min_common_fraction
                            || std::min(surface.diameter, other.diameter)
                                / std::max(surface.diameter, other.diameter)
                                < profile.min_common_fraction) {
                            continue;
                        }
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
                //Compatible Historical observations counted every translated
                // shape match, including physically separate static walls.
                if (association == GeometryAssociation::direct_overlap &&
                    separated(contours[i], tracks.at(identity).last, profile))
                    remote.push_back({i, identity});
                else
                    result.add(i, identity);
            }
        }
    }
    if (!remote.empty()) resolve_stationary_pairs(result, remote, contours, tracks, profile);
    return result;
}

// A point is covered only inside an observed ordered segment, never by
// extrapolating its ends. Parameter order prevents a folded/reversed match.
std::optional<double> path_parameter(Point p, const Cluster& path, double tolerance) {
    std::optional<double> position;
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t i = 1; i < path.points.size(); ++i) {
        const auto a = path.points[i - 1], b = path.points[i];
        if (p.x == a.x && p.y == a.y) return static_cast<double>(i - 1);
        if (p.x == b.x && p.y == b.y) return static_cast<double>(i);
        const Point d{b.x - a.x, b.y - a.y};
        const double squared = d.x * d.x + d.y * d.y;
        if (squared == 0) continue;
        const double u = ((p.x - a.x) * d.x + (p.y - a.y) * d.y) / squared;
        if (u < 0 || u > 1) continue;
        const double error = distance(p, {a.x + u * d.x, a.y + u * d.y});
        if (error <= tolerance && error < best) {
            best = error;
            position = static_cast<double>(i - 1) + u;
        }
    }
    return position;
}

double cross(Point a, Point b) { return a.x * b.y - a.y * b.x; }

bool foreground_covers(Point point, const Observation& observation,
                       const GeometryProfile& profile, double depth_error) {
    if (!observation.beams || !observation.contour) return false;
    const auto& beams = *observation.beams;
    const auto& own = (observation.untrimmed ? observation.untrimmed : observation.contour)->indices;
    for (std::size_t i = 1; i < beams.size(); ++i) {
        const auto& a = beams[i - 1];
        const auto& b = beams[i];
        if (a.kind != BeamKind::hit || b.kind != BeamKind::hit
            || !a.endpoint_odom || !b.endpoint_odom
            || a.origin_odom.x != b.origin_odom.x || a.origin_odom.y != b.origin_odom.y
            || std::find(own.begin(), own.end(), a.index) != own.end()
            || std::find(own.begin(), own.end(), b.index) != own.end()) continue;
        const auto origin = a.origin_odom;
        const auto first = *a.endpoint_odom, second = *b.endpoint_odom;
        const double range = std::max(distance(origin, first), distance(origin, second));
        if (distance(first, second) > profile.cluster_gap_m + profile.cluster_gap_per_m * range) continue;
        const Point ray{point.x - origin.x, point.y - origin.y};
        const Point edge{second.x - first.x, second.y - first.y};
        const Point offset{first.x - origin.x, first.y - origin.y};
        const double determinant = cross(ray, edge);
        if (determinant == 0) continue;
        const double t = cross(offset, edge) / determinant;
        const double u = cross(offset, ray) / determinant;
        // The actual foreground chord must intersect this sightline strictly
        // before the point, with depth separation exceeding measurement error.
        const double roundoff = 64 * std::numeric_limits<double>::epsilon()
            * std::max({1.0, std::abs(t), std::abs(u)});
        if (t > roundoff && t < 1 - roundoff && u >= -roundoff && u <= 1 + roundoff
            && (1 - t) * std::hypot(ray.x, ray.y) > depth_error) return true;
    }
    return false;
}

struct PathInterval { std::size_t first, last; };

std::optional<PathInterval> covered_interval(const Cluster& current, const Observation& prior,
                                            double tolerance, const GeometryProfile& profile,
                                            bool explain_ends = true) {
    std::optional<PathInterval> interval;
    double parameter = -1;
    bool ended = false;
    for (std::size_t i = 0; i < current.points.size(); ++i) {
        const auto at = path_parameter(current.points[i], *prior.contour, tolerance);
        if (at) {
            if (ended || *at < parameter) return std::nullopt;
            parameter = *at;
            if (!interval) interval = PathInterval{i, i};
            interval->last = i;
        } else {
            if (interval) ended = true;
            if (explain_ends && !foreground_covers(current.points[i], prior, profile,
                profile.stable_residual_m - tolerance)) return std::nullopt;
        }
    }
    return interval;
}

Cluster slice(const Cluster& cluster, PathInterval interval) {
    Cluster result;
    for (auto i = interval.first; i <= interval.last; ++i) {
        GeometryBeam beam{cluster.indices[i], BeamKind::hit, {0, 0}, cluster.points[i]};
        result.append(beam, cluster.points[i], 0);
    }
    // Preserve the original range-dependent measurement bound after slicing.
    result.radius = cluster.radius;
    return result;
}

// Each triangle's minimum altitude is its minimum enclosing strip width.
// Width > 2*error rules out a common line inside the existing point-error
// balls. Two vertex-disjoint certificates prevent one outlier supplying the
// entire anchor. Farthest-pair selection is conservative, not a fitted angle
// threshold: failure simply leaves the ordinary contour path in charge.
bool identifiable_shape(const Cluster& contour, double error) {
    std::vector<bool> used(contour.points.size(), false);
    for (unsigned certificate = 0; certificate < 2; ++certificate) {
        double longest = 0;
        std::size_t a = 0, b = 0, c = 0;
        for (std::size_t i = 0; i < contour.points.size(); ++i) {
            if (used[i]) continue;
            for (auto j = i + 1; j < contour.points.size(); ++j) {
                if (used[j]) continue;
                const double length = distance(contour.points[i], contour.points[j]);
                if (length > longest) { longest = length; a = i; b = j; }
            }
        }
        if (longest == 0 || !std::isfinite(longest)) return false;
        const auto first = contour.points[a], second = contour.points[b];
        const Point axis{second.x - first.x, second.y - first.y};
        double width = 0;
        for (std::size_t i = 0; i < contour.points.size(); ++i) {
            if (used[i] || i == a || i == b) continue;
            const auto point = contour.points[i];
            const double altitude = std::abs(cross(axis, {point.x - first.x, point.y - first.y})) / longest;
            if (altitude > width) { width = altitude; c = i; }
        }
        const double roundoff = 64 * std::numeric_limits<double>::epsilon()
            * std::max({1.0, longest, std::abs(first.x), std::abs(first.y),
                        std::abs(second.x), std::abs(second.y)});
        if (!(width > 2 * error + roundoff) || !std::isfinite(width)) return false;
        used[a] = used[b] = used[c] = true;
    }
    return true;
}

struct VisibleEvidence {
    Cluster contour;
    std::shared_ptr<const GeometryScanKey> first;
    double common = 1;
    double upper = 0;
};

std::optional<VisibleEvidence> visible_evidence(const Window& history,
        const std::shared_ptr<const Observation>& baseline, const GeometryProfile& profile,
        std::uint64_t span, std::size_t sample_limit) {
    if (history.size() < profile.min_independent_frames) return std::nullopt;
    auto start = history.size() - profile.min_independent_frames;
    while (start && history.back().key->ros_stamp_ns - history[start].key->ros_stamp_ns < span) --start;
    if (history.back().key->ros_stamp_ns - history[start].key->ros_stamp_ns < span) return std::nullopt;
    const auto& current = history.back();
    if (!current.contour) return std::nullopt;
    PathInterval core{0, current.contour->points.size() - 1};
    // Once bound, a partial contour remains anchored even after its exposed
    // ends stop changing. New points still need the full raw history below.
    bool changed = static_cast<bool>(baseline);
    std::vector<const Observation*> references;
    for (auto i = start; i + 1 < history.size(); ++i) references.push_back(&history[i]);

    for (const auto* old : references) {
        if (!old->contour) return std::nullopt;
        const double tolerance = profile.stable_residual_m - old->surface->error - current.surface->error;
        if (tolerance < 0) return std::nullopt;
        const auto forward = covered_interval(*current.contour, *old, tolerance, profile);
        const auto reverse = covered_interval(*old->contour, current, tolerance, profile);
        if (!forward || !reverse) return std::nullopt;
        changed |= forward->first != 0 || forward->last + 1 != current.contour->points.size()
            || reverse->first != 0 || reverse->last + 1 != old->contour->points.size();
        core.first = std::max(core.first, forward->first);
        core.last = std::min(core.last, forward->last);
    }
    if (!changed || core.first >= core.last) return std::nullopt;
    auto retained = slice(*current.contour, core);
    const auto shape = retained.summarize(profile, sample_limit);
    if (!identifiable_shape(retained, shape.error)) return std::nullopt;
    VisibleEvidence result{std::move(retained), history[start].key};
    for (const auto* old : references) {
        const double tolerance = profile.stable_residual_m - old->surface->error - current.surface->error;
        // Outside this common core can be visible (newly exposed) in the old
        // frame too. Do not reclassify it as occluded: use ordered projection
        // solely to extract the old observations of the already proved core.
        std::optional<PathInterval> overlap;
        for (std::size_t i = 0; i < old->contour->points.size(); ++i) {
            if (path_parameter(old->contour->points[i], result.contour, tolerance)) {
                if (!overlap) overlap = PathInterval{i, i};
                overlap->last = i;
            }
        }
        if (!overlap || overlap->first == overlap->last) return std::nullopt;
        const auto old_contour = slice(*old->contour, *overlap);
        const auto old_shape = old_contour.summarize(profile, sample_limit);
        if (!identifiable_shape(old_contour, old_shape.error)) return std::nullopt;
        const auto metric = residual(old_shape, shape, profile.stable_residual_m);
        if (metric.common < profile.min_common_fraction || metric.upper > profile.stable_residual_m) return std::nullopt;
        result.common = std::min(result.common, metric.common);
        result.upper = std::max(result.upper, metric.upper);
    }
    if (baseline) {
        const double tolerance = profile.stable_residual_m - baseline->surface->error - current.surface->error;
        if (tolerance < 0) return std::nullopt;
        const auto old_core = covered_interval(*baseline->contour, current, tolerance, profile);
        // New geometry has its own history above; the binding baseline guards
        // only the originally confirmed geometry and must not lend it age.
        const auto current_core = covered_interval(result.contour, *baseline, tolerance, profile, false);
        if (!old_core || !current_core || old_core->first >= old_core->last
            || current_core->first >= current_core->last) return std::nullopt;
        const auto old_anchor = slice(*baseline->contour, *old_core);
        const auto current_anchor = slice(result.contour, *current_core);
        const auto a = old_anchor.summarize(profile, sample_limit);
        const auto b = current_anchor.summarize(profile, sample_limit);
        if (!identifiable_shape(old_anchor, a.error)
            || !identifiable_shape(current_anchor, b.error)) return std::nullopt;
        const auto metric = residual(a, b, profile.stable_residual_m);
        if (metric.common < profile.min_common_fraction || metric.upper > profile.stable_residual_m) return std::nullopt;
        result.common = std::min(result.common, metric.common);
        result.upper = std::max(result.upper, metric.upper);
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
    template<class A> void runtime_fields(A& a) { a(key,host_boot_id,geometry_id,sample_steady_ns,received_steady_ns); }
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
        track.partial_confirmation.reset();
        if (frame.contour) append(track.visible, frame, limits.max_frames);
        else track.visible.clear();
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
        // A previously proved common core must not disappear while a changed
        // full-contour window is still rebuilding. Its raw visible history
        // continues to qualify every retained point independently.
        const auto visible = (!stable || !window_complete(track.stable, active_profile, span))
            ? visible_evidence(track.visible, track.partial_baseline,
                active_profile, span, limits.samples_per_contour) : std::nullopt;
        if (stable) {
            append(track.stable, frame, limits.max_frames);
            track.motion.assign(1, frame);
        } else {
            track.stable.assign(1, frame);
            track.confirmed = false;
            append(track.motion, frame, limits.max_frames);
            if (visible) track.motion.assign(1, frame);
            else if (window_complete(track.motion, active_profile, span)) {
                const auto motion = bound ? *bound : residual(*track.motion.front().surface,
                    *frame.surface, active_profile.stable_residual_m);
                if (motion.common >= active_profile.min_common_fraction
                    && motion.lower >= active_profile.motion_residual_m) {
                    if (!track.supports.empty()) {
                        result.moved_support_ids.insert(result.moved_support_ids.end(),
                            std::make_move_iterator(track.supports.begin()),
                            std::make_move_iterator(track.supports.end()));
                        track.supports.clear();
                    }
                    // A candidate also owns qualified view evidence. Confirmed
                    // motion must invalidate that identity before reacquisition.
                    track.identity = increment(next_id);
                    track.baseline.reset();
                    track.partial_baseline.reset();
                    track.motion.assign(1, frame);
                    track.stable.assign(1, frame);
                }
            }
        }
        track.last = frame;
        if (visible) {
            auto confirmation = std::make_shared<Observation>(frame);
            confirmation->contour = std::make_shared<const Cluster>(visible->contour);
            confirmation->surface = std::make_shared<const Surface>(
                visible->contour.summarize(active_profile, limits.samples_per_contour));
            // Candidates need the same geometric identity guard as supports;
            // persisting a support is not a prerequisite for a runtime anchor.
            if (!track.partial_baseline) track.partial_baseline = confirmation;
            track.partial_confirmation = std::move(confirmation);
            track.confirmed = true;
            result.stable.push_back({track.identity, visible->contour.indices, visible->contour.points,
                *visible->first, *frame.key, visible->common, visible->upper, track.supports});
            return true;
        }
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

std::vector<std::uint64_t> GeometryTracker::active_track_ids() const {
    std::vector<std::uint64_t> ids;
    ids.reserve(state_->tracks.size());
    for (const auto& entry : state_->tracks) ids.push_back(entry.first);
    return ids;
}

void GeometryTracker::bind_support(TrackId local_track_id, const std::vector<std::string>& support_ids,
                                   bool cell_segment_proven) {
    if (!std::all_of(support_ids.begin(), support_ids.end(),
        [](const std::string& id) { return id.size() <= 128 && nonblank(id); })) {
        throw std::invalid_argument("invalid support binding");
    }
    std::set<std::string> requested(support_ids.begin(), support_ids.end());
    if (requested.size() != support_ids.size()) {
        throw std::invalid_argument("invalid support binding");
    }
    auto& tracks = state_->tracks;
    const auto found = tracks.find(local_track_id);
    if (found == tracks.end() || (!found->second.confirmed && !cell_segment_proven)) {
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
    if (cell_segment_proven) {
        requested.insert(track.supports.begin(), track.supports.end());
        track.supports.assign(requested.begin(), requested.end());
    } else track.supports = support_ids;
    if (track.partial_confirmation) {
        if (!track.partial_baseline) track.partial_baseline = track.partial_confirmation;
        if (!track.baseline) track.baseline = track.partial_baseline->surface;
    } else if (!track.baseline) {
        track.baseline = track.last.surface;
    }
}

GeometryEvidence GeometryTracker::update(const GeometryScan& scan, const GeometryProfile* profile,
                                         std::uint64_t now_steady_ns, bool check_historical_deadline,
                                         CellTrackFrame* cell_tracks) {
    auto& current = *state_;
    if (cell_tracks) *cell_tracks = {};
    const auto evidence = [&](GeometryStatus status) {
        return GeometryEvidence{scan.key, current.revision, status, {}, {}};
    };
    if (!profile) {
        reset();
        return evidence(GeometryStatus::profile_missing);
    }
    const auto span = validate_profile(*profile);
    if (profile->min_independent_frames > current.limits.max_frames) {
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
    const auto beams = clusters->size() > 1
        ? std::make_shared<const std::vector<GeometryBeam>>(scan.beams) : nullptr;
    for (const auto& cluster : *clusters) {
        const auto contour = beams ? std::make_shared<const Cluster>(cluster) : nullptr;
        observations.push_back({key, std::make_shared<const Surface>(
            cluster.summarize(*profile, current.limits.samples_per_contour)), contour, beams, contour});
    }
    const auto matches = associate(observations, current.tracks, *profile, current.limits.max_candidates,
                                   scan.association);
    if (!matches) {
        return publish(accepted(GeometryStatus::candidate_capacity), {});
    }

    Tracks next;
    if (cell_tracks) {
        cell_tracks->continuous = current.previous.has_value();
        for (const auto& [id, track] : current.tracks) {
            if (!matches->reverse.count(id)) cell_tracks->unmatched.push_back(id);
        }
    }
    auto result = accepted(observations.empty() ? GeometryStatus::insufficient_or_ambiguous
                                                : GeometryStatus::ready);
    for (std::size_t i = 0; i < observations.size(); ++i) {
        const auto& frame = observations[i];
        const auto& match = matches->forward[i];
        // advance can move the cluster's arrays into the qualified result.
        auto indices = cell_tracks ? (*clusters)[i].indices : std::vector<std::size_t>{};
        if (match.edges == 1 && matches->reverse.at(match.identity) == 1) {
            auto track = current.tracks.at(match.identity);
            if (!current.advance(track, frame, (*clusters)[i], *profile, span, result)) {
                result.status = GeometryStatus::insufficient_or_ambiguous;
            }
            if (cell_tracks) {
                if (track.identity != match.identity) cell_tracks->restarted.push_back(track.identity);
                cell_tracks->beams.emplace(track.identity, std::move(indices));
            }
            next.emplace(track.identity, std::move(track));
        } else {
            const auto identity = increment(current.next_id);
            if (cell_tracks && match.edges) cell_tracks->restarted.push_back(identity);
            if (cell_tracks) cell_tracks->beams.emplace(identity, std::move(indices));
            next.emplace(identity, Track{identity, frame, {frame}, {frame}, {}, false, {},
                frame.contour ? Window{frame} : Window{}});
            result.status = GeometryStatus::insufficient_or_ambiguous;
        }
    }
    return publish(std::move(result), std::move(next));
}

void GeometryTracker::forget_support(const std::string& id) {
    for (auto& entry : state_->tracks) {
        auto& ids = entry.second.supports;
        ids.erase(std::remove(ids.begin(), ids.end(), id), ids.end());
    }
}

std::vector<std::uint8_t> GeometryTracker::encode_runtime(std::size_t max_bytes) const {
    const auto& s=*state_;
    return runtime::encode("MVGEORT1",max_bytes,[&](auto& a) {
        a(s.limits,s.tracks,s.previous,s.profile,s.next_id,s.revision);
    });
}
GeometryTracker GeometryTracker::restore_runtime(const std::vector<std::uint8_t>& bytes,std::size_t max_bytes) {
    GeometryTracker result;
    auto& s=*result.state_;
    runtime::decode(bytes,"MVGEORT1",max_bytes,[&](auto& a) {
        a(s.limits);
        const State validate_limits(s.limits);
        (void)validate_limits;
        a(s.tracks,s.previous,s.profile,s.next_id,s.revision);
    });
    if(s.tracks.size()>s.limits.max_tracks || (!s.tracks.empty() && (!s.previous || !s.profile)))
        throw std::invalid_argument("invalid geometry runtime roots");
    if(s.profile) {
        (void)validate_profile(*s.profile);
        if(s.profile->min_independent_frames>s.limits.max_frames) throw std::invalid_argument("runtime profile capacity");
    }
    std::set<const Surface*> surfaces;
    std::set<const Cluster*> contours;
    std::set<const std::vector<GeometryBeam>*> frames;
    const auto surface=[&](const std::shared_ptr<const Surface>& p) {
        if(!p) throw std::invalid_argument("missing runtime surface");
        if(surfaces.insert(p.get()).second && (p->samples.empty() || p->samples.size()>s.limits.samples_per_contour
            || p->count<p->samples.size() || p->diameter<0 || p->error<0))
            throw std::invalid_argument("invalid runtime surface");
    };
    const auto contour=[&](const std::shared_ptr<const Cluster>& p) {
        if(p && contours.insert(p.get()).second && (p->indices.empty() || p->indices.size()!=p->points.size() || p->radius<0))
            throw std::invalid_argument("invalid runtime contour");
    };
    const auto observation=[&](const Observation& value) {
        if(!value.key || !s.previous || !s.previous->key || value.key->ros_stamp_ns>s.previous->key->ros_stamp_ns)
            throw std::invalid_argument("invalid runtime observation key");
        surface(value.surface);contour(value.contour);contour(value.untrimmed);
        if(value.beams && frames.insert(value.beams.get()).second) {
            if(value.beams->size()>65536) throw std::invalid_argument("runtime geometry beam bounds");
            for(const auto& beam:*value.beams) if(beam.kind!=BeamKind::hit && beam.kind!=BeamKind::self
                && beam.kind!=BeamKind::invalid && beam.kind!=BeamKind::clear)
                throw std::invalid_argument("runtime beam kind");
        }
    };
    for(const auto& [id,track]:s.tracks) {
        if(!id || id!=track.identity || id>s.next_id || track.stable.size()>s.limits.max_frames
            || track.motion.size()>s.limits.max_frames || track.visible.size()>s.limits.max_frames)
            throw std::invalid_argument("invalid runtime track");
        std::set<std::string> bindings;
        for(const auto& support:track.supports) if(support.size()>128 || !nonblank(support) || !bindings.insert(support).second)
            throw std::invalid_argument("invalid runtime support binding");
        observation(track.last);
        for(const auto* window:{&track.stable,&track.motion,&track.visible}) for(const auto& item:*window) observation(item);
        if(track.baseline) surface(track.baseline);
        if(track.partial_confirmation) observation(*track.partial_confirmation);
        if(track.partial_baseline) observation(*track.partial_baseline);
    }
    if(s.previous && !s.previous->key) throw std::invalid_argument("missing runtime previous key");
    return result;
}

}  // namespace minimal_vehicle::native
