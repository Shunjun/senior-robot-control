#pragma once

#include "free_evidence.hpp"

#include <map>
#include <memory>

namespace minimal_vehicle::native {

enum class BeamKind { hit, self, invalid, clear };

struct GeometryBeam {
    std::size_t index;
    BeamKind kind;
    Point origin_odom;
    std::optional<Point> endpoint_odom;
    // 归档波束序号、类型及里程计系中的起终点。
    template<class A> void runtime_fields(A& a) { a(index,kind,origin_odom,endpoint_odom); }
};

struct GeometryScanKey {
    ScanSource source;
    std::uint64_t sequence;
    std::uint64_t ros_stamp_ns;
    std::string source_epoch;
    std::string raw_gid;
    std::string bridge_gid;
    // 保存扫描来源、序号、时间和发布者身份。
    template<class A> void runtime_fields(A& a) { a(source,sequence,ros_stamp_ns,source_epoch,raw_gid,bridge_gid); }
};

struct GeometryScan {
    GeometryScanKey key;
    std::uint64_t sample_steady_ns;
    std::uint64_t received_steady_ns;
    std::uint64_t valid_until_steady_ns;
    std::string host_boot_id;
    std::string geometry_id;
    std::vector<GeometryBeam> beams;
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
    // 按固定次序归档误差模型及几何判定阈值。
    template<class A> void runtime_fields(A& a) { a(profile_id,evidence_digest,range_sigma_m,odom_translation_error_m,odom_yaw_error_rad,max_scan_distortion_m,cluster_gap_m,cluster_gap_per_m,stable_residual_m,motion_residual_m,min_common_fraction,min_independent_frames,min_span_s); }
};

struct GeometryLimits {
    std::size_t max_frames = 8;
    std::size_t max_clusters = 256;
    std::size_t max_tracks = 256;
    std::size_t max_candidates = 8;
    std::size_t samples_per_contour = 32;
    // 保存跟踪窗口及聚类、关联和采样预算。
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
};

class GeometryTracker {
public:
    // 按给定资源上限创建几何跟踪器。
    explicit GeometryTracker(GeometryLimits limits = {});
    // 释放几何跟踪状态。
    ~GeometryTracker();

    // Single owner. Points already include original odom compensation. The
    // owner resets on reference changes; map corrections never enter here.
    // 处理一帧几何观测，返回稳定轮廓和移动支撑，可选输出单元轨迹。
    GeometryEvidence update(const GeometryScan& scan, const GeometryProfile* profile,
                            std::uint64_t now_steady_ns, bool check_historical_deadline = true,
                            CellTrackFrame* cell_tracks = nullptr);
    // 复制轨迹状态供试算下一帧。
    GeometryTracker(const GeometryTracker& other);
    // 无异常地交换两套跟踪状态。
    void swap(GeometryTracker& other) noexcept;
    // 丢弃当前跨帧关联历史。
    void reset() noexcept;
    // 在字节预算内编码跟踪状态。
    std::vector<std::uint8_t> encode_runtime(std::size_t max_bytes) const;
    // 验证归档内容并重建跟踪器。
    static GeometryTracker restore_runtime(const std::vector<std::uint8_t>& bytes, std::size_t max_bytes);

    // Call after the fixed owner commits the supporting members.
    // 为指定轨迹登记独占的稳定支撑标识。
    void bind_support(std::uint64_t local_track_id, const std::vector<std::string>& support_ids,
                      bool cell_segment_proven = false);
    // 列出所有已绑定的支撑，供分配时避让。
    std::vector<std::string> bound_support_ids() const;
    // Runtime identity only; unqualified surviving tracks can retain view
    // evidence without displaying or confirming an unqualified contour.
    // 列出有效轨迹，供清理过期候选。
    std::vector<std::uint64_t> active_track_ids() const;

private:
    struct State;
    std::unique_ptr<State> state_;
};

}  // namespace minimal_vehicle::native
