#include "n10plus_geometry_profile.hpp"
#include "adaptive_trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <map>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string_view>

namespace {

using namespace minimal_vehicle::native;

template<class... Fields>
void read(std::istream& input, Fields&... fields) {
    if (!(input >> ... >> fields)) {
        throw std::runtime_error("incomplete geometry trace");
    }
}

std::string_view name(GeometryStatus status) {
    switch (status) {
    case GeometryStatus::ready: return "ready";
    case GeometryStatus::profile_missing: return "profile_missing";
    case GeometryStatus::profile_exceeds_capacity: return "profile_exceeds_capacity";
    case GeometryStatus::expired: return "expired";
    case GeometryStatus::non_independent: return "non_independent";
    case GeometryStatus::cluster_capacity: return "cluster_capacity";
    case GeometryStatus::track_capacity: return "track_capacity";
    case GeometryStatus::candidate_capacity: return "candidate_capacity";
    case GeometryStatus::insufficient_or_ambiguous: return "insufficient_or_ambiguous";
    }
    throw std::runtime_error("unknown geometry status");
}

BeamKind beam_kind(std::string_view kind) {
    if (kind == "hit") {
        return BeamKind::hit;
    }
    if (kind == "self") {
        return BeamKind::self;
    }
    if (kind == "invalid") {
        return BeamKind::invalid;
    }
    if (kind == "clear") {
        return BeamKind::clear;
    }
    throw std::runtime_error("unknown beam kind");
}

void read_key(std::istream& input, GeometryScanKey& key) {
    read(input, key.sequence, key.ros_stamp_ns, key.source.backend_boot, key.source.bridge_boot_id,
         key.source.capture_generation, key.source.clock_generation, key.source_epoch,
         key.raw_gid, key.bridge_gid);
}

void emit_key(const GeometryScanKey& key) {
    std::cout << ' ' << key.sequence << ' ' << key.ros_stamp_ns << ' ' << key.source.backend_boot
              << ' ' << key.source.bridge_boot_id << ' ' << key.source.capture_generation
              << ' ' << key.source.clock_generation << ' ' << key.source_epoch
              << ' ' << key.raw_gid << ' ' << key.bridge_gid;
}

void emit_ids(char tag, const std::vector<std::string>& ids) {
    std::cout << tag;
    for (const auto& id : ids) {
        std::cout << ' ' << id;
    }
    std::cout << '\n';
}

void emit(const GeometryEvidence& evidence) {
    std::cout << "E " << evidence.evidence_revision << ' ' << name(evidence.status);
    emit_key(evidence.key);
    std::cout << ' ' << evidence.stable.size() << '\n';
    for (const auto& contour : evidence.stable) {
        std::cout << "S " << contour.local_track_id << ' ' << std::fixed << std::setprecision(12)
                  << contour.common_fraction << ' ' << contour.max_residual_m;
        emit_key(contour.first_key);
        emit_key(contour.last_key);
        std::cout << ' ' << contour.odom_surface.size() << ' ' << contour.support_ids.size();
        for (const auto& id : contour.support_ids) {
            std::cout << ' ' << id;
        }
        std::cout << '\n';
        for (std::size_t i = 0; i < contour.odom_surface.size(); ++i) {
            const auto point = contour.odom_surface[i];
            std::cout << "H " << contour.beam_indices.at(i) << ' ' << std::scientific
                      << std::setprecision(17) << point.x << ' ' << point.y << '\n';
        }
    }
    emit_ids('M', evidence.moved_support_ids);
}

void check_n10plus_geometry_profile() {
    GeometryTracker wall;
    GeometryTracker moving;
    for (std::uint64_t i = 0; i < 9; ++i) {
        const auto stamp = 1'000'000'000 + i * 100'000'000;
        GeometryScan scan{
            {{"boot", "lidar", 1, 1}, i + 1, stamp, "map", {}, {}},
            stamp, stamp, 0, "boot", "laser", {}};
        for (std::size_t index = 0; index < 18; ++index) {
            scan.beams.push_back({index, BeamKind::hit, {0.0, 0.0},
                                  Point{4.0, 0.045 * static_cast<double>(index)}});
        }
        const auto stationary = wall.update(scan, &n10plus_geometry_profile, stamp, false);
        if (stationary.stable.size() != (i >= 5 ? 1u : 0u)) {
            throw std::runtime_error("N10 Plus preset did not confirm a static wall after half a second");
        }
        if (i == 5) {
            std::vector<std::string> supports;
            for (int j = 0; j < 2049; ++j) supports.push_back("c" + std::to_string(j+1));
            wall.bind_support(stationary.stable.front().local_track_id, supports, true);
            auto restored = GeometryTracker::restore_runtime(wall.encode_runtime(1 << 20), 1 << 20);
            if (restored.bound_support_ids().size() != supports.size())
                throw std::runtime_error("large support binding lost on restore");
        }
        for (auto& beam : scan.beams) {
            beam.endpoint_odom->x += 0.12 * static_cast<double>(i);
        }
        if (!moving.update(scan, &n10plus_geometry_profile, stamp, false).stable.empty()) {
            throw std::runtime_error("N10 Plus preset confirmed continuously moving geometry as static");
        }
    }
}

void check_sparse_observations_do_not_exceed_profile_capacity() {
    GeometryTracker tracker({2, 256, 256, 8, 32});
    auto profile = n10plus_geometry_profile;
    profile.min_independent_frames = 2;
    profile.min_span_s = 10;
    GeometryScan scan{{{"boot", "lidar", 1, 1}, 1, 1'000'000'000, "map", {}, {}},
                      1'000'000'000, 1'000'000'000, 0, "boot", "laser", {}};
    for (unsigned i = 0; i < 18; ++i) scan.beams.push_back({i, BeamKind::hit, {0, 0}, Point{4, .045 * i}});
    const auto first = tracker.update(scan, &profile, scan.sample_steady_ns, false);
    if (first.status == GeometryStatus::profile_exceeds_capacity || !first.stable.empty())
        throw std::runtime_error("sparse profile was rejected for a removed gap reachability limit");
    scan.key.sequence = 2;
    scan.key.ros_stamp_ns = scan.sample_steady_ns = scan.received_steady_ns = 20'000'000'000;
    if (tracker.update(scan, &profile, scan.sample_steady_ns, false).stable.size() != 1)
        throw std::runtime_error("two real observations spanning ten seconds lost their wall window");
    if (tracker.update(scan, &profile, scan.sample_steady_ns, false).status != GeometryStatus::non_independent)
        throw std::runtime_error("removing gap accepted a duplicate wall observation");
    scan.key.sequence = 1;
    scan.key.ros_stamp_ns = scan.sample_steady_ns = scan.received_steady_ns = 19'000'000'000;
    if (tracker.update(scan, &profile, scan.sample_steady_ns, false).status != GeometryStatus::non_independent)
        throw std::runtime_error("removing gap accepted a reversed wall observation");
    scan.key.source.backend_boot = "other-boot";
    scan.key.sequence = 3;
    scan.key.ros_stamp_ns = scan.sample_steady_ns = scan.received_steady_ns = 30'000'000'000;
    if (!tracker.update(scan, &profile, scan.sample_steady_ns, false).stable.empty())
        throw std::runtime_error("removing gap let another source borrow wall evidence");
}

void check_parallel_corridor_tracks() {
    GeometryTracker tracker, historical;
    std::map<std::uint64_t, std::vector<std::size_t>> original;
    std::map<std::uint64_t, std::vector<std::size_t>> previous;
    const auto trace = synthetic::generate("corridor");
    // The first eight scans contain both full walls, before any drift or
    // occlusion. A translated shape match used to replace both IDs each scan.
    for (const auto& frame : trace.circles) {
        auto scan = frame.scan;
        if (scan.key.sequence > 8) break;
        CellTrackFrame current;
        const auto result = tracker.update(scan, &n10plus_geometry_profile, scan.sample_steady_ns, false, &current);
        if (original.empty()) original = current.beams;
        if (original.size() != 2 || current.beams != original)
            throw std::runtime_error("translated wall broke the original corridor associations");
        const bool ready = scan.key.sequence >= 6; // Five 100 ms intervals cover the profile span.
        if (result.stable.size() != (ready ? 2u : 0u))
            throw std::runtime_error("corridor walls did not respect the original confirmation window");

        scan.association = GeometryAssociation::shape_only;
        CellTrackFrame old;
        const auto replay = historical.update(scan, &n10plus_geometry_profile, scan.sample_steady_ns, false, &old);
        if (!replay.stable.empty() || old.beams.size() != 2 || old.beams == previous)
            throw std::runtime_error("legacy journal would gain new corridor supports");
        previous = std::move(old.beams);
    }
}

void check_impossible_candidates_do_not_consume_capacity() {
    GeometryTracker tracker({8, 256, 256, 1, 32});
    GeometryTracker ambiguous({8, 256, 256, 1, 32});
    for (std::uint64_t frame = 0; frame < 9; ++frame) {
        const auto stamp = 1'000'000'000 + frame * 100'000'000;
        GeometryScan scan{{{"boot", "lidar", 1, 1}, frame + 1, stamp, "map", {}, {}},
                          stamp, stamp, 0, "boot", "laser", {}};
        for (std::size_t i = 0; i < 18; ++i) {
            scan.beams.push_back({i, BeamKind::hit, {0, 0}, Point{4, .045 * i}});
        }
        const auto wall = scan.beams;
        // Same coarse neighbourhood, but one-point surfaces have common=0.
        for (std::size_t i = 0; i < 9; ++i) {
            scan.beams.push_back({scan.beams.size(), BeamKind::invalid, {0, 0}, std::nullopt});
            scan.beams.push_back({scan.beams.size(), BeamKind::hit, {0, 0}, Point{4.2, .04 * i}});
        }
        const auto result = tracker.update(scan, &n10plus_geometry_profile, stamp, false);
        if (result.status == GeometryStatus::candidate_capacity
            || result.stable.size() != (frame >= 5 ? 1u : 0u)) {
            throw std::runtime_error("impossible coarse candidates reset the static wall");
        }
        scan.beams = wall;
        scan.beams.push_back({18, BeamKind::invalid, {0, 0}, std::nullopt});
        for (auto beam : wall) {
            beam.index += 19;
            scan.beams.push_back(beam);
        }
        const auto duplicate = ambiguous.update(scan, &n10plus_geometry_profile, stamp, false);
        if (!duplicate.stable.empty()
            || (frame == 1 && duplicate.status != GeometryStatus::candidate_capacity)) {
            throw std::runtime_error("real candidate overflow became a unique match");
        }
    }
}

GeometryScan complete_room(unsigned frame, double target) {
    constexpr double pi = 3.14159265358979323846;
    const auto stamp = frame ? 2'000'000'000ULL + (frame - 1) * 100'000'000ULL : 1'000'000'000ULL;
    GeometryScan scan{{{"boot", "lidar", 1, 1}, frame + 1, stamp, "map", {}, {}},
                      stamp, stamp, 0, "boot", "laser", {}};
    for (unsigned i = 0; i < 360; ++i) {
        const double angle = -pi + i * (2 * pi / 360);
        const auto dx = std::cos(angle), dy = std::sin(angle);
        const auto a = dx ? ((dx > 0 ? 5.0 : -3.0) - .15) / dx : std::numeric_limits<double>::infinity();
        const auto b = dy ? (dy > 0 ? 4.0 : -2.0) / dy : std::numeric_limits<double>::infinity();
        auto range = std::min(a, b);
        if (frame && dx > 0) {
            const auto patch = (target - .15) / dx;
            if (patch > 0 && std::abs(patch * dy) <= .3) range = std::min(range, patch);
        }
        const double received = static_cast<float>(-pi) + i * static_cast<double>(static_cast<float>(2 * pi / 360));
        range = static_cast<float>(range);
        scan.beams.push_back({i, BeamKind::hit, {.15, 0},
            Point{.15 + range * std::cos(received), range * std::sin(received)}});
    }
    return scan;
}

void check_runtime_snapshot() {
    GeometryTracker original;
    for(unsigned i=1;i<=4;++i) {
        const auto scan=complete_room(i,std::numeric_limits<double>::infinity());
        CellTrackFrame tracks;
        original.update(scan,&n10plus_geometry_profile,scan.sample_steady_ns,false,&tracks);
    }
    const GeometryTracker frozen(original);
    const auto bytes=frozen.encode_runtime(2*1024*1024);
    auto restored=GeometryTracker::restore_runtime(bytes,2*1024*1024);
    for(unsigned i=5;i<=12;++i) {
        const auto scan=complete_room(i,std::numeric_limits<double>::infinity());
        CellTrackFrame left,right;
        const auto a=original.update(scan,&n10plus_geometry_profile,scan.sample_steady_ns,false,&left);
        const auto b=restored.update(scan,&n10plus_geometry_profile,scan.sample_steady_ns,false,&right);
        if(a.status!=b.status || a.stable.size()!=b.stable.size() || left.beams!=right.beams
            || original.encode_runtime(2*1024*1024)!=restored.encode_runtime(2*1024*1024))
            throw std::runtime_error("geometry runtime snapshot changed continuation");
    }
    if(frozen.encode_runtime(2*1024*1024)!=bytes) throw std::runtime_error("geometry frozen shared frame changed");
    bool rejected=false;try{(void)frozen.encode_runtime(32);}catch(const std::length_error&){rejected=true;}
    if(!rejected)throw std::runtime_error("geometry runtime budget truncated");
}

void check_visible_room_core_and_endpoint_age() {
    GeometryTracker tracker;
    std::map<std::pair<double, double>, std::uint64_t> births;
    bool right = false, extended = false, reoccluded = false;
    std::uint64_t right_track = 0;
    for (unsigned frame = 0; frame < 26; ++frame) {
        const double target = frame < 15 ? 2 + .12 * (frame ? frame - 1 : 0)
            : (frame < 20 ? 3.56 : 1.0);
        auto scan = complete_room(frame, target);
        std::map<std::pair<double, double>, std::uint64_t> visible;
        for (const auto& beam : scan.beams) {
            const auto point = *beam.endpoint_odom;
            const auto key = std::make_pair(point.x, point.y);
            const auto old = births.find(key);
            visible[key] = old == births.end() ? scan.key.ros_stamp_ns : old->second;
        }
        births.swap(visible);
        const auto evidence = tracker.update(scan, &n10plus_geometry_profile, scan.sample_steady_ns, false);
        if (!evidence.moved_support_ids.empty()) throw std::runtime_error("occlusion revoked a static core binding");
        for (const auto& contour : evidence.stable) {
            for (const auto point : contour.odom_surface) {
                const auto born = births.at({point.x, point.y});
                if (contour.first_key.ros_stamp_ns < born) {
                    throw std::runtime_error("newly exposed endpoint inherited an older evidence window");
                }
            }
            const auto contains = [&](std::size_t beam) {
                return std::find(contour.beam_indices.begin(), contour.beam_indices.end(), beam)
                    != contour.beam_indices.end();
            };
            if (contains(200) && contains(300)) {
                if (frame < 6) throw std::runtime_error("visible core bypassed original profile qualification");
                if (!right_track) right_track = contour.local_track_id;
                if (right_track != contour.local_track_id) throw std::runtime_error("visible core changed identity");
                if (!contour.support_ids.empty() && contour.support_ids != std::vector<std::string>{"right"}) {
                    throw std::runtime_error("visible core inherited another support");
                }
                tracker.bind_support(contour.local_track_id, {"right"});
                if (frame < 15) right = true;
                if (contains(186) && frame >= 15) extended = true;
                if (frame >= 20) reoccluded = true;
            }
        }
    }
    if (!right || !extended || !reoccluded) {
        throw std::runtime_error("visible corner, independently aged extension or later occlusion failed");
    }
}

void check_occluded_straight_and_noisy_line() {
    constexpr double pi = 3.14159265358979323846;
    // Both physical ends of a finite, tangentially sliding line are hidden.
    // Foreground changes make a growing visible overlap; it is not an anchor.
    for (unsigned noise = 0; noise < 3; ++noise) {
        GeometryTracker tracker;
        for (unsigned frame = 0; frame < 14; ++frame) {
            const auto stamp = 1'000'000'000ULL + frame * 100'000'000ULL;
            GeometryScan scan{{{"boot", "lidar", 1, 1}, frame + 1, stamp, "map", {}, {}},
                              stamp, stamp, 0, "boot", "laser", {}};
            for (unsigned i = 0; i <= 30; ++i) {
                const double angle = i * pi / 180, dx = std::cos(angle), dy = std::sin(angle);
                double range = 4.85 / dx;
                if (noise == 1) range += (i % 2 ? .01 : -.01);
                if (noise == 2 && i == 18) range += .12;
                const double patch = (1.85 + .12 * frame) / dx;
                if (patch * dy <= .3) range = patch;
                if (i >= 25) range = 1.85 / dx;
                scan.beams.push_back({i, BeamKind::hit, {.15, 0},
                    Point{.15 + range * dx, range * dy}});
            }
            const auto e = tracker.update(scan, &n10plus_geometry_profile, stamp, false);
            for (const auto& contour : e.stable) {
                // The original path already confirms the 18..24 fragment
                // from frame 6 when that outlier separates the contour.
                // Preserve it, but permit no additional overlap confirmation.
                const bool original_fragment = noise == 2 && frame >= 6
                    && contour.beam_indices.front() == 18 && contour.beam_indices.back() == 24;
                if (contour.beam_indices.front() < 25 && !original_fragment) {
                    throw std::runtime_error("occluded line noise=" + std::to_string(noise)
                        + " frame=" + std::to_string(frame) + " first=" + std::to_string(contour.beam_indices.front()));
                }
            }
        }
    }
}

void check_ordinary_slow_motion_with_unrelated_foreground() {
    for (const bool foreground : {false, true}) {
        for (const bool tangent : {false, true}) {
            GeometryTracker tracker;
            bool moved = false;
            for (unsigned frame = 0; frame < 100; ++frame) {
                const auto stamp = 1'000'000'000ULL + frame * 100'000'000ULL;
                GeometryScan scan{{{"boot", "lidar", 1, 1}, frame + 1, stamp, "map", {}, {}},
                                  stamp, stamp, 0, "boot", "laser", {}};
                for (unsigned i = 0; i < 18; ++i) {
                    scan.beams.push_back({i, BeamKind::hit, {0, 0},
                        Point{4 + (tangent ? 0 : .005 * frame), .045 * i + (tangent ? .005 * frame : 0)}});
                }
                if (foreground) {
                    scan.beams.push_back({18, BeamKind::invalid, {0, 0}, std::nullopt});
                    for (unsigned i = 0; i < 18; ++i) scan.beams.push_back({19 + i, BeamKind::hit,
                        {0, 0}, Point{2, 2 + .045 * i}});
                }
                const auto e = tracker.update(scan, &n10plus_geometry_profile, stamp, false);
                if (!e.moved_support_ids.empty()) {
                    if (tangent || frame != 86 || e.moved_support_ids != std::vector<std::string>{"slow"}) {
                        throw std::runtime_error("ordinary cumulative baseline revocation changed");
                    }
                    moved = true;
                }
                for (const auto& contour : e.stable) {
                    if (contour.beam_indices.front() != 0) continue;
                    if (frame < 5) throw std::runtime_error("slow motion confirmed earlier than the original path");
                    tracker.bind_support(contour.local_track_id, {"slow"});
                }
            }
            if (moved == tangent) throw std::runtime_error("ordinary slow motion revocation boundary changed");
        }
    }
}

void replay(std::istream& input) {
    std::unique_ptr<GeometryTracker> tracker;
    GeometryProfile profile{};
    char tag;
    while (input >> tag) {
        if (tag == 'I') {
            std::string scenario;
            GeometryLimits limits;
            read(input, scenario, limits.max_frames, limits.max_clusters, limits.max_tracks,
                 limits.max_candidates, limits.samples_per_contour);
            tracker = std::make_unique<GeometryTracker>(limits);
            std::cout << "I " << scenario << '\n';
            continue;
        }
        if (!tracker) {
            throw std::runtime_error("missing tracker");
        }
        if (tag == 'P') {
            //Compatible: frozen legacy traces still carry the removed gap field.
            double legacy_gap;
            read(input, profile.profile_id, profile.evidence_digest, profile.range_sigma_m,
                 profile.odom_translation_error_m, profile.odom_yaw_error_rad,
                 profile.max_scan_distortion_m, profile.cluster_gap_m, profile.cluster_gap_per_m,
                 profile.stable_residual_m, profile.motion_residual_m, profile.min_common_fraction,
                 profile.min_independent_frames, profile.min_span_s, legacy_gap);
            continue;
        }
        if (tag == 'F') {
            bool use_profile;
            std::uint64_t now;
            GeometryScan scan;
            read(input, use_profile, now, scan.sample_steady_ns, scan.received_steady_ns,
                 scan.valid_until_steady_ns, scan.host_boot_id, scan.geometry_id);
            read_key(input, scan.key);
            std::size_t count;
            read(input, count);
            scan.beams.reserve(count);
            for (std::size_t i = 0; i < count; ++i) {
                GeometryBeam beam;
                std::string kind;
                bool endpoint;
                read(input, beam.index, kind, beam.origin_odom.x, beam.origin_odom.y, endpoint);
                beam.kind = beam_kind(kind);
                if (endpoint) {
                    auto& point = beam.endpoint_odom.emplace();
                    read(input, point.x, point.y);
                }
                scan.beams.push_back(beam);
            }
            emit(tracker->update(scan, use_profile ? &profile : nullptr, now));
        } else if (tag == 'B') {
            std::uint64_t identity;
            std::size_t count;
            read(input, identity, count);
            std::vector<std::string> ids(count);
            for (auto& id : ids) {
                read(input, id);
            }
            try {
                tracker->bind_support(identity, ids);
                std::cout << "B " << identity << " applied\n";
            } catch (const std::invalid_argument& error) {
                std::cout << "B " << identity << ' ' << error.what() << '\n';
            }
        } else if (tag == 'R') {
            tracker->reset();
            std::cout << "R\n";
        } else {
            throw std::runtime_error("unknown trace tag");
        }
        emit_ids('A', tracker->bound_support_ids());
    }
}

}  // namespace

int main(int argc, char** argv) {
    try {
        if (argc != 2) {
            throw std::runtime_error("usage: geometry_tracker_test TRACE");
        }
        std::ifstream input(argv[1]);
        if (!input) {
            throw std::runtime_error("could not open geometry trace");
        }
        std::ios::sync_with_stdio(false);
        check_runtime_snapshot();
        check_n10plus_geometry_profile();
        check_sparse_observations_do_not_exceed_profile_capacity();
        check_impossible_candidates_do_not_consume_capacity();
        check_parallel_corridor_tracks();
        check_visible_room_core_and_endpoint_age();
        check_occluded_straight_and_noisy_line();
        check_ordinary_slow_motion_with_unrelated_foreground();
        replay(input);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
