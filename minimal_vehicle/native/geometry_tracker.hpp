#pragma once

#include "free_evidence.hpp"

#include <map>
#include <memory>

namespace minimal_vehicle::native {

enum class BeamKind { hit, self, invalid, clear };

struct BeamPrefix {
    std::optional<Point> free_end, revoke_end, obstacle;
};
struct DepthCell { Point odom; std::uint8_t state; std::int64_t stamp=0; };

struct GeometryBeam {
    std::size_t index;
    BeamKind kind;
    Point origin_odom;
    std::optional<Point> endpoint_odom;
    // Current-frame free-space and view tests only. View errors are persisted
    // independently. //Compatible Historical contours retain their old layout.
    std::optional<double> position_error_m{};
    // Current frame only. Archived contours never grant free space.
    std::optional<BeamPrefix> prefix{};
    std::optional<Point> measured_end() const {
        if (kind == BeamKind::clear) return {};
        return prefix ? prefix->free_end : kind==BeamKind::hit ? endpoint_odom : std::nullopt;
    }
    std::optional<Point> crossing_end() const {
        if (kind == BeamKind::clear) return {}; // inferred rays cannot retire walls
        return prefix ? prefix->revoke_end : measured_end();
    }
    template<class A> void runtime_fields(A& a) { a(index,kind,origin_odom,endpoint_odom); }
};

struct GeometryScanKey {
    ScanSource source;
    std::uint64_t sequence;
    std::uint64_t ros_stamp_ns;
    std::string source_epoch;
    std::string raw_gid;
    std::string bridge_gid;
    template<class A> void runtime_fields(A& a) { a(source,sequence,ros_stamp_ns,source_epoch,raw_gid,bridge_gid); }
};

enum class GeometryAssociation {
    direct_overlap,
    //Compatible Select for journal records predating direct overlap.
    shape_only,
};

inline constexpr std::uint64_t current_map_write_version = 5;

//Compatible Unmarked and v1 journals use the original hit window.
constexpr bool scores_surfaces(std::uint64_t version) { return version >= 2; }

struct GeometryScan {
    GeometryScanKey key;
    std::uint64_t sample_steady_ns;
    std::uint64_t received_steady_ns;
    std::uint64_t valid_until_steady_ns;
    std::string host_boot_id;
    std::string geometry_id;
    std::vector<GeometryBeam> beams;
    GeometryAssociation association = GeometryAssociation::direct_overlap;
    std::uint64_t map_write_version = current_map_write_version;
    std::optional<std::vector<DepthCell>> depth{};
};

// Pass an explicit, owner-supplied profile. These are evidence parameters,
// separate from engineering limits and vehicle runtime qualification.
struct GeometryProfile {
    std::string profile_id;
    std::string evidence_digest;
    double range_sigma_m;
    double odom_translation_error_m;
    double odom_yaw_error_rad;
    double max_scan_distortion_m;
    double cluster_gap_m;
    double cluster_gap_per_m;
    double stable_residual_m;
    double motion_residual_m;
    double min_common_fraction;
    std::size_t min_independent_frames;
    double min_span_s;
    template<class A> void runtime_fields(A& a) { a(profile_id,evidence_digest,range_sigma_m,odom_translation_error_m,odom_yaw_error_rad,max_scan_distortion_m,cluster_gap_m,cluster_gap_per_m,stable_residual_m,motion_residual_m,min_common_fraction,min_independent_frames,min_span_s); }
};

struct GeometryLimits {
    std::size_t max_frames = 8;
    std::size_t max_clusters = 256;
    std::size_t max_tracks = 256;
    std::size_t max_candidates = 8;
    std::size_t samples_per_contour = 32;
    template<class A> void runtime_fields(A& a) { a(max_frames,max_clusters,max_tracks,max_candidates,samples_per_contour); }
};

enum class GeometryStatus {
    ready,
    profile_missing,
    profile_exceeds_capacity,
    expired,
    non_independent,
    cluster_capacity,
    track_capacity,
    candidate_capacity,
    insufficient_or_ambiguous,
};

struct GeometryContour {
    std::uint64_t local_track_id;
    std::vector<std::size_t> beam_indices;
    std::vector<Point> odom_surface;
    GeometryScanKey first_key;
    GeometryScanKey last_key;
    double common_fraction;
    double max_residual_m;
    std::vector<std::string> support_ids;
};

struct GeometryEvidence {
    GeometryScanKey key;
    std::uint64_t evidence_revision;
    GeometryStatus status;
    std::vector<GeometryContour> stable;
    std::vector<std::string> moved_support_ids;
};

// Optional per-scan associations for the 3 cm cell owner. Only stable
// contours in GeometryEvidence can qualify a surface or bind supports.
struct CellTrackFrame {
    std::map<std::uint64_t, std::vector<std::size_t>> beams;
    std::vector<std::uint64_t> unmatched;
    bool continuous = false;
    // Identities created by ambiguity or confirmed movement must start clean.
    std::vector<std::uint64_t> restarted;
};

class GeometryTracker {
public:
    explicit GeometryTracker(GeometryLimits limits = {});
    ~GeometryTracker();

    // Single owner. Points already include original odom compensation. The
    // owner resets on reference changes; map corrections never enter here.
    GeometryEvidence update(const GeometryScan& scan, const GeometryProfile* profile,
                            std::uint64_t now_steady_ns, bool check_historical_deadline = true,
                            CellTrackFrame* cell_tracks = nullptr);
    GeometryTracker(const GeometryTracker& other);
    void swap(GeometryTracker& other) noexcept;
    void reset() noexcept;
    std::vector<std::uint8_t> encode_runtime(std::size_t max_bytes) const;
    static GeometryTracker restore_runtime(const std::vector<std::uint8_t>& bytes, std::size_t max_bytes);

    // Call after the fixed owner commits the supporting members.
    void bind_support(std::uint64_t local_track_id, const std::vector<std::string>& support_ids,
                      bool cell_segment_proven = false);
    std::vector<std::string> bound_support_ids() const;
    void forget_support(const std::string& id);
    // Runtime identity only; unqualified surviving tracks can retain view
    // evidence without displaying or confirming an unqualified contour.
    std::vector<std::uint64_t> active_track_ids() const;

private:
    struct State;
    std::unique_ptr<State> state_;
};

}  // namespace minimal_vehicle::native
