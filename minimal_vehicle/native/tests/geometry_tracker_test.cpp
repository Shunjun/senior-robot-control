#include "n10plus_geometry_profile.hpp"

#include <fstream>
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
        for (auto& beam : scan.beams) {
            beam.endpoint_odom->x += 0.12 * static_cast<double>(i);
        }
        if (!moving.update(scan, &n10plus_geometry_profile, stamp, false).stable.empty()) {
            throw std::runtime_error("N10 Plus preset confirmed continuously moving geometry as static");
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
            read(input, profile.profile_id, profile.evidence_digest, profile.range_sigma_m,
                 profile.odom_translation_error_m, profile.odom_yaw_error_rad,
                 profile.max_scan_distortion_m, profile.cluster_gap_m, profile.cluster_gap_per_m,
                 profile.stable_residual_m, profile.motion_residual_m, profile.min_common_fraction,
                 profile.min_independent_frames, profile.min_span_s, profile.max_gap_s);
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
        check_n10plus_geometry_profile();
        replay(input);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
