#include "n10plus_geometry_profile.hpp"
#include "map_write.hpp"
#include "observation_ledger.hpp"
#include "terrain_record.hpp"
#include <lslidar_msgs/msg/terrain_sweep.hpp>
#include "relocalization_index.hpp"
#include "tracking_consistency.hpp"
#include <lslidar_msgs/msg/compensated_sweep.hpp>
#include <lslidar_driver/scan_builder_geometry.hpp>
#include "stable_evidence.hpp"
#include "cell_evidence.hpp"
#include "senior_motion_estimation/scan_matcher.hpp"

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/any_executable.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/serialization.hpp"
#include "std_msgs/msg/u_int64.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "slam_toolbox/slam_toolbox_async.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/exceptions.h"

#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/json_parser.hpp>
#include <boost/uuid/random_generator.hpp>
#include <boost/uuid/uuid_io.hpp>
#include <openssl/evp.h>
#include <openssl/sha.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <locale>
#include <limits>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace minimal_vehicle::native {
namespace {
namespace loc = minimal_vehicle::relocalization;

constexpr double no_return_clear_distance_m = 5.0;

using Scan = sensor_msgs::msg::LaserScan;
using Sweep = lslidar_msgs::msg::CompensatedSweep;
using Terrain = lslidar_msgs::msg::TerrainSweep;
struct SweepInput {
    Sweep::ConstSharedPtr legacy;
    Terrain::ConstSharedPtr terrain;
    const Sweep* operator->() const { return terrain ? &terrain->sweep : legacy.get(); }
    const Sweep& operator*() const { return *operator->(); }
    explicit operator bool() const { return operator->()!=nullptr; }
};
// Private to the SDK buffer. Never change the parent of a physical frame.
constexpr char virtual_laser[] = "mv_circle_end_projection";
using Anchors = std::map<std::string, AnchorPose2D>;
using OwnerGate = std::recursive_mutex;
using Steady = std::chrono::steady_clock;
using Bytes = std::vector<std::uint8_t>;
using Digest = std::array<unsigned char, SHA256_DIGEST_LENGTH>;
using Json = boost::property_tree::ptree;
Json parse_json(const std::string& text) {
    if (text.size() > 2*observation_limit+legacy_limit) throw std::length_error("journal command bounds");
    Json value; std::istringstream stream(text); boost::property_tree::read_json(stream,value);
    return value;
}
std::uint64_t json_u64(const Json& value, const std::string& key) {
    const auto text=value.get<std::string>(key);
    if (text.empty() || (text.size()>1 && text[0]=='0') || text.find_first_not_of("0123456789")!=std::string::npos)
        throw std::invalid_argument("invalid uint64 "+key);
    std::size_t end=0;const auto number=std::stoull(text,&end);
    if(end!=text.size()) throw std::invalid_argument("invalid uint64 "+key);
    return number;
}
//Compatible Old records have no fixed protocol. Only an applied record
// may omit it. A refusal must also be reproduced by replay_record.
bool replayable_terminal(const Json& m) {
    if (!m.get<std::string>("error").empty() || m.get<bool>("legacy")) return false;
    const auto status = m.get<int>("fixed_status");
    if (m.count("fixed_protocol") && json_u64(m, "fixed_protocol") != 1) return false;
    if (!status) return !m.count("fixed_rejection");
    if (status != static_cast<int>(StableFrameStatus::capacity) || !m.count("fixed_protocol")) return false;
    const auto reason = m.get<std::string>("fixed_rejection");
    if (reason != "hit_footprint" && reason != "world_tail" && reason != "local_tail"
        && reason != "ray_span" && reason != "invalid_ray" && reason != "candidate_ray"
        && reason != "projection" && reason != "raster_extent") return false;
    const bool registered = m.get<bool>("sdk_registered");
    const auto id = m.get<int>("sdk_unique_id");
    const auto graph = json_u64(m,"graph_before");
    const auto evidence = json_u64(m,"evidence_before");
    const auto after = json_u64(m,"evidence_after");
    const auto stamp = json_u64(m,"source_stamp_ns");
    const auto gate_stamp = json_u64(m,"continuation.gate_stamp_ns");
    return m.get<bool>("sdk_callback_entered") && !m.get<bool>("receipted_replay")
        && json_u64(m,"continuation.gate_calls") && gate_stamp && gate_stamp <= stamp
        && (!m.get<bool>("sdk_addscan_entered") || gate_stamp == stamp)
        && stamp == json_u64(m,"continuation.source_stamp_ns")
        && json_u64(m,"sampled_steady_ns") == json_u64(m,"continuation.sampled_steady_ns")
        && json_u64(m,"persistent_before") <= evidence && json_u64(m,"persistent_after") <= after
        && json_u64(m,"sdk_anchor_count") && graph + registered == json_u64(m,"graph_after")
        && (registered ? m.get<bool>("sdk_addscan_entered") && id >= 0
                         && id == m.get<int>("continuation.basis.anchor_id") : id == -1)
        && (after == evidence ? json_u64(m,"persistent_after") == json_u64(m,"persistent_before")
                              : registered && after == evidence + 1 && json_u64(m,"persistent_after") == after);
}

std::array<double,3> json_pose(const Json& value) {
    std::array<double,3> result{};std::size_t i=0;
    for(const auto& entry:value) {
        if(i==3) throw std::invalid_argument("pose length");
        result[i]=entry.second.get_value<double>();
        if(!std::isfinite(result[i++])) throw std::invalid_argument("nonfinite pose");
    }
    if(i!=3) throw std::invalid_argument("pose length");return result;
}

struct MapWrite {
    std::uint64_t graph;
    int anchor;
    std::optional<AnchorPose2D> delta;
    std::uint64_t version = current_map_write_version;
};

std::optional<MapWrite> recorded_write(const Json& metadata) {
    //Compatible Historical records have no write transform and use shape-only tracking.
    if (!metadata.count("map_write_version") && !metadata.count("map_write")) return std::nullopt;
    const auto& write = metadata.get_child("map_write");
    if (metadata.count("map_write") != 1 || metadata.count("fixed_protocol") != 1
        || metadata.count("map_write_version") != 1
        || write.size() != 3 || !write.count("graph") || !write.count("anchor") || !write.count("delta"))
        throw std::invalid_argument("unsupported map write");
    MapWrite result{json_u64(write, "graph"), write.get<int>("anchor"), std::nullopt,
                    json_u64(metadata, "map_write_version")};
    //Compatible v1 carries the same transform, but still uses the hit window.
    if (!result.version || result.version > current_map_write_version) throw std::invalid_argument("map write version");
    const bool registered = metadata.get<bool>("sdk_registered");
    if (result.graph != json_u64(metadata, "graph_after") || result.anchor < 0
        || !metadata.get<bool>("sdk_callback_entered") || metadata.get<bool>("receipted_replay")
        || result.anchor != metadata.get<int>("continuation.basis.anchor_id")
        || (registered && (!metadata.get<bool>("sdk_addscan_entered")
                           || result.anchor != metadata.get<int>("sdk_unique_id")))
        || (!registered && metadata.get<int>("sdk_unique_id") != -1))
        throw std::invalid_argument("map write binding differs");
    const auto& delta = write.get_child("delta");
    if (delta.empty() && delta.data() == "none") return result;
    if (registered || !metadata.count("algorithm_version")
        || result.graph != json_u64(metadata, "graph_before"))
        throw std::invalid_argument("map write cannot override formal anchor");
    for (const auto& entry : delta)
        if (!entry.first.empty() || !entry.second.empty()) throw std::invalid_argument("map write pose");
    const auto pose = json_pose(delta);
    result.delta = AnchorPose2D{{pose[0], pose[1]}, pose[2]};
    return result;
}

Bytes read_bytes(const std::string& path) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        throw std::runtime_error("could not read " + path);
    }
    return {std::istreambuf_iterator<char>(input), {}};
}

Digest hash_file(const std::string& path) {
    std::ifstream input(path, std::ios::binary);
    std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)> context(EVP_MD_CTX_new(), &EVP_MD_CTX_free);
    if (!input || !context || EVP_DigestInit_ex(context.get(), EVP_sha256(), nullptr) != 1) {
        throw std::runtime_error("could not hash " + path);
    }
    std::array<char, 65536> block;
    std::uint64_t size = 0;
    while (input.read(block.data(), block.size()) || input.gcount()) {
        const auto count = static_cast<std::size_t>(input.gcount());
        if (EVP_DigestUpdate(context.get(), block.data(), count) != 1) {
            throw std::runtime_error("could not hash " + path);
        }
        size += count;
    }
    Digest result;
    if (!input.eof() || input.bad() || !size || EVP_DigestFinal_ex(context.get(), result.data(), nullptr) != 1) {
        throw std::runtime_error("could not finish hashing " + path);
    }
    return result;
}

Digest hash_bytes(const Bytes& bytes) {
    Digest result;
    if (!SHA256(bytes.data(), bytes.size(), result.data())) {
        throw std::runtime_error("could not hash stable checkpoint bytes");
    }
    return result;
}

void write_bytes(const std::string& path, const Bytes& bytes) {
    const auto staging = path + ".tmp";
    std::ofstream output(staging, std::ios::binary | std::ios::trunc);
    output.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    output.close();
    if (!output) {
        throw std::runtime_error("could not write " + path);
    }
    std::filesystem::rename(staging, path);
}

Bytes fixed_proof(const std::string& prefix, const Bytes& payload) {
    Bytes proof;
    for (const auto& part : {hash_bytes(payload), hash_file(prefix + ".posegraph"), hash_file(prefix + ".data")}) {
        proof.insert(proof.end(), part.begin(), part.end());
    }
    return proof;
}

void write_fixed(const std::string& prefix, const Bytes& payload, const Bytes& pixels) {
    auto proof = fixed_proof(prefix, payload);
    const auto raster_hash = hash_bytes(pixels);
    proof.insert(proof.end(), raster_hash.begin(), raster_hash.end());
    write_bytes(prefix + ".fixed", payload);
    write_bytes(prefix + ".fixed-grid", pixels);
    // The receipt goes last. A caller only consumes it after service completion.
    write_bytes(prefix + ".fixed-proof", proof);
}

std::string new_identity() {
    return boost::uuids::to_string(boost::uuids::random_generator{}());
}

AnchorPose2D anchor_pose(const karto::Pose2& value) {
    return {{value.GetX(), value.GetY()}, value.GetHeading()};
}

std::string anchor_digest(const Anchors& anchors) {
    std::vector<unsigned char> bytes;
    const auto append_u64 = [&](std::uint64_t value) {
        for (unsigned shift = 0; shift < 64; shift += 8) {
            bytes.push_back(static_cast<unsigned char>(value >> shift));
        }
    };
    const auto append_coordinate = [&](double value) {
        if (!std::isfinite(value)) {
            throw std::invalid_argument("nonfinite corrected anchor");
        }
        if (value == 0.0) {
            value = 0.0;
        }
        std::uint64_t bits;
        static_assert(sizeof bits == sizeof value);
        std::memcpy(&bits, &value, sizeof bits);
        append_u64(bits);
    };
    append_u64(anchors.size());
    for (const auto& [id, anchor] : anchors) {
        append_u64(id.size());
        bytes.insert(bytes.end(), id.begin(), id.end());
        append_coordinate(anchor.translation.x);
        append_coordinate(anchor.translation.y);
        append_coordinate(anchor.yaw);
    }
    unsigned char digest[SHA256_DIGEST_LENGTH];
    if (!SHA256(bytes.data(), bytes.size(), digest)) {
        throw std::runtime_error("could not hash anchor table");
    }
    constexpr char hex[] = "0123456789abcdef";
    std::string result;
    result.reserve(2 * sizeof digest);
    for (const auto byte : digest) {
        result.push_back(hex[byte >> 4]);
        result.push_back(hex[byte & 15]);
    }
    return result;
}

//Compatible: Humble can dispatch the SDK scan filter on its dedicated TF
// thread. Fence executor work (including SDK services) with that callback.
// Acquire the gate only after waiting for an executable.
class OwnerExecutor final : public rclcpp::executors::SingleThreadedExecutor {
public:
    explicit OwnerExecutor(OwnerGate& gate) : gate_(gate) {}

    void spin() override {
        if (spinning.exchange(true)) {
            throw std::logic_error("SLAM executor already spinning");
        }
        try {
            while (rclcpp::ok() && spinning.load()) {
                rclcpp::AnyExecutable work;
                if (get_next_executable(work, std::chrono::nanoseconds{-1})) {
                    std::lock_guard<OwnerGate> lock(gate_);
                    execute_any_executable(work);
                    work.callback_group.reset();
                }
            }
        } catch (...) {
            spinning.store(false);
            throw;
        }
        spinning.store(false);
    }

private:
    OwnerGate& gate_;
};

struct BasisPin {
    int anchor_id;
    AnchorPose2D raw_odom;
};

class StableSlam final : public slam_toolbox::AsynchronousSlamToolbox {
public:
    explicit StableSlam(OwnerGate& gate)
        : AsynchronousSlamToolbox(rclcpp::NodeOptions{}), gate_(gate) {}

    ~StableSlam() override {
        //Compatible: join the Humble TF listener before removing filter callbacks.
        tfL_.reset();
        scan_filter_.reset();
        scan_filter_sub_.reset();
    }

    void start() {
        std::lock_guard<OwnerGate> lock(gate_);
        raster_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
            "stable_map", rclcpp::QoS(1).transient_local());
        cell_pub_ = create_publisher<std_msgs::msg::UInt8MultiArray>(
            "stable_cells_v1", rclcpp::QoS(1).transient_local());
        observation_pub_ = create_publisher<std_msgs::msg::String>("stable_observation", 10);
        configure();
        if (declare_parameter<bool>("compensated_input", false)) {
            scan_filter_sub_->unsubscribe();
            // The private control topic is latched so a late reader sees only
            // the selected session's latest decision. No live writes on boot.
            input_control_ = create_subscription<std_msgs::msg::String>(
                "live_input", rclcpp::QoS(1).transient_local(),
                [this](std_msgs::msg::String::ConstSharedPtr msg) {
                    std::lock_guard<OwnerGate> lock(gate_);
                    if (msg->data == "pause") {
                        live_input_ = false;
                        scan_filter_->clear();
                        pending_sweeps_.clear();
                    } else if (mode_ == "live" && msg->data == "live:" + attempt_) {
                        live_input_ = true;
                    }
                });
            const auto topic=declare_parameter<std::string>("terrain_sweep_topic","");
            if (!topic.empty()) {
                terrain_sub_=create_subscription<Terrain>(topic,rclcpp::QoS(16),
                    [this](Terrain::ConstSharedPtr t){ receive_sweep({{},std::move(t)}); });
            } else {
                //Compatible CompensatedSweep v1 retains its original topic and CDR.
                sweep_sub_=create_subscription<Sweep>("/lidar/compensated_sweep",rclcpp::SensorDataQoS(),
                    [this](Sweep::ConstSharedPtr s){ receive_sweep({std::move(s),{}}); });
            }
        }
        journal_drain_ = create_service<std_srvs::srv::Trigger>("journal/drain",
            [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                   std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
                std::lock_guard<OwnerGate> lock(gate_);
                try { response->message = journal_.drain(); response->success = true; }
                catch (const std::exception& error) { response->message = error.what(); }
            });
        journal_result_ = create_publisher<std_msgs::msg::String>("journal/result", rclcpp::QoS(10).transient_local());
        journal_command_ = create_subscription<std_msgs::msg::String>("journal/command", 10,
            [this](std_msgs::msg::String::ConstSharedPtr value) { journal_command(value->data); });
        journal_state_ = create_service<std_srvs::srv::Trigger>("journal/state",
            [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                   std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
                std::lock_guard<OwnerGate> lock(gate_);response->success=true;
                response->message=journal_state();
            });
        journal_ack_ = create_subscription<std_msgs::msg::UInt64>("journal/ack", 10,
            [this](std_msgs::msg::UInt64::ConstSharedPtr value) {
                std::lock_guard<OwnerGate> lock(gate_);
                if (!journal_.acknowledge(value->data))
                    RCLCPP_WARN(get_logger(), "Invalid journal ACK ignored");
            });
#ifdef MINIMAL_VEHICLE_JOURNAL_TESTING
        journal_fault_ = create_service<std_srvs::srv::Trigger>("journal/test_fail_after_sdk",
            [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                   std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
                std::lock_guard<OwnerGate> lock(gate_);
                fail_after_sdk_ = true;
                response->success = true;
            });
#endif
    }

private:
    OwnerGate& gate_;
    const std::string boot_ = new_identity();
    std::string evidence_epoch_ = boot_;
    std::uint64_t runtime_freeze_ns_=0,runtime_encode_ns_=0,runtime_bytes_=0;
    static constexpr std::size_t runtime_budget_ = 32u*1024u*1024u;
    std::string reference_ = new_identity();
    ObservationLedger journal_{boot_};
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr journal_drain_;
    rclcpp::Subscription<std_msgs::msg::UInt64>::SharedPtr journal_ack_;
#ifdef MINIMAL_VEHICLE_JOURNAL_TESTING
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr journal_fault_;
    bool fail_after_sdk_ = false;
#endif
    rclcpp::Subscription<Sweep>::SharedPtr sweep_sub_;
    rclcpp::Subscription<Terrain>::SharedPtr terrain_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr input_control_;
    bool live_input_ = false;
    SweepInput match_sample_;
    std::int64_t last_match_stamp_ = 0;
    std::deque<std::pair<Scan::ConstSharedPtr, SweepInput>> pending_sweeps_;
    struct PreparedObservation {
        Bytes scan, odom, laser;
        geometry_msgs::msg::TransformStamped laser_tf, base_laser_tf;
        AnchorPose2D raw{};
        std::uint64_t sampled=0, stamp=0;
        std::uint64_t graph_before=0, evidence_before=0, persistent_before=0;
        SweepInput sweep;
        std::vector<GeometryBeam> rays;
        std::optional<AnchorPose2D> local_anchor{};
        std::optional<MapWrite> write{};
        std::uint64_t depth_through=0;
    };
    std::optional<PreparedObservation> processing_;
    bool sdk_addscan_entered_ = false;
    AnchorPose2D sdk_raw_{};
    int fixed_status_ = 4;
    std::string fixed_rejection_;
    std::string last_continuation_ = "{}";
    std::optional<geometry_msgs::msg::TransformStamped> continuation_extrinsic_;
    std::string cached_result_ = "null";
    std::string last_context_ = "{}", map_id_, mode_ = "live", last_request_id_, last_request_hash_, last_result_ = "null";
    std::uint64_t content_generation_ = 0, restored_watermark_ = 0;
    std::map<std::uint64_t,std::string> replay_hashes_;
    bool managed_restore_ = false, processing_replay_ = false, sdk_callback_seen_ = false;
    std::uint64_t sdk_gate_calls_=0, sdk_gate_stamp_=0;
    AnchorPose2D sdk_gate_pose_{};
    std::size_t sdk_seed_iterations_=0;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr journal_result_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr journal_command_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr journal_state_;

    template<class Message> static Message uncdr(const Bytes& value) {
        rclcpp::SerializedMessage serialized(value.size());
        auto& raw=serialized.get_rcl_serialized_message();
        std::memcpy(raw.buffer,value.data(),value.size());raw.buffer_length=value.size();
        Message message;rclcpp::Serialization<Message> codec;codec.deserialize_message(&serialized,&message);return message;
    }

    using Pose = senior_motion_estimation::scan_matching::Pose;
    using Transform = geometry_msgs::msg::TransformStamped;
    struct Bridge {
        Pose pose;
        std::string id, parent, previous, proof_hash;
        std::uint64_t through, stamp;
        bool reanchor = false;
        std::string json() const {
            std::ostringstream out;out.imbue(std::locale::classic());out.precision(17);
            out<<"{\"id\":"<<observation_text(id)<<",\"parent\":"<<observation_text(parent)
               <<",\"previous\":"<<observation_text(previous)
               <<(reanchor ? ",\"frames\":3,\"evidence_sha256\":" : ",\"witness_sha256\":")
               <<observation_text(proof_hash)<<",\"through\":"<<through
               <<",\"stamp_ns\":"<<stamp<<",\"pose\":["<<pose.x<<','<<pose.y<<','<<pose.yaw<<"]}";
            return out.str();
        }
    };
    std::optional<Bridge> bridge_, qualified_;
    Pose qualified_map_odom_{};
    std::unique_ptr<pose_utils::GetPoseHelper> physical_pose_helper_;
    // No TransformListener is ever attached to the historical validation buffer.
    std::unique_ptr<tf2_ros::Buffer> historical_tf_;
    std::unique_ptr<pose_utils::GetPoseHelper> historical_physical_, historical_pose_;
    void begin_historical_tf() {
        historical_pose_.reset();historical_physical_.reset();
        historical_tf_=std::make_unique<tf2_ros::Buffer>(get_clock());
        historical_physical_=std::make_unique<pose_utils::GetPoseHelper>(historical_tf_.get(),base_frame_,odom_frame_);
        historical_pose_=std::make_unique<pose_utils::GetPoseHelper>(historical_tf_.get(),base_frame_,odom_frame_);
    }
    void end_historical_tf() noexcept {
        historical_pose_.reset();historical_physical_.reset();historical_tf_.reset();
    }
    Steady::time_point qualification_deadline_{};
    std::string terminal_digest_;
    static bool hex_id(const std::string& s, std::size_t n) {
        return s.size()==n && s.find_first_not_of("0123456789abcdef")==std::string::npos;
    }
    static Pose pose3(const Json& tree) {
        const auto a=json_pose(tree);return {a[0],a[1],a[2]};
    }
    static Pose pose3(const AnchorPose2D& p) {return {p.translation.x,p.translation.y,p.yaw};}
    static Pose physical_pose(const Transform& t) {
        return {t.transform.translation.x,t.transform.translation.y,tf2::getYaw(t.transform.rotation)};
    }
    static tf2::Transform rigid(Pose p) {
        tf2::Quaternion q;q.setRPY(0,0,p.yaw);return tf2::Transform(q,tf2::Vector3(p.x,p.y,0));
    }
    Pose canonical(Pose p) const {return bridge_?compose(bridge_->pose,p):p;}
    static std::optional<Bridge> saved_bridge(const Json& metadata) {
        auto b=metadata.get_child_optional("continuation.reanchor");
        const bool reanchor=bool(b);
        if(reanchor) {
            if(metadata.count("algorithm_version")==0 || metadata.get_child_optional("continuation.bridge")
                || b->count("witness_sha256") || json_u64(*b,"frames")!=3
                || b->get<std::string>("id")!=metadata.get<std::string>("evidence_epoch_id"))
                throw std::invalid_argument("invalid reanchor proof");
        } else {
            //Compatible: original stationary handoffs do not start a clock epoch.
            b=metadata.get_child_optional("continuation.bridge");
        }
        if(!b) return {};
        Bridge value{pose3(b->get_child("pose")),b->get<std::string>("id"),b->get<std::string>("parent"),
                     b->get<std::string>("previous"),b->get<std::string>(reanchor?"evidence_sha256":"witness_sha256"),
                     json_u64(*b,"through"),json_u64(*b,"stamp_ns"),reanchor};
        if(!hex_id(value.id,32) || !hex_id(value.parent,64) || (!value.previous.empty()&&!hex_id(value.previous,32))
           || !hex_id(value.proof_hash,64) || !value.through || !value.stamp) throw std::invalid_argument("invalid stored bridge identity");
        return value;
    }
    static std::optional<MapWrite> checked_write(const Json& metadata) {
        auto write = recorded_write(metadata);
        if (!write || !write->delta) return write;
        auto body = pose3(metadata.get_child("raw_odom"));
        if (const auto bridge = saved_bridge(metadata)) body = compose(bridge->pose, body);
        const auto corrected = compose(pose3(*write->delta), body);
        // Check at the body, not the logical origin. A writable LocalWallFit
        // stays within one 3 cm cell and the solver's angular search interval.
        const double shift = std::hypot(corrected.x - body.x, corrected.y - body.y);
        if (!std::isfinite(shift) || shift > .03 + 1e-9 || std::abs(write->delta->yaw) > .0873 + 1e-9)
            throw std::invalid_argument("recorded correction outside writable fit");
        return write;
    }
    void install_bridge(const Bridge& next) {
        // One private child of physical odom, never broadcast on the ROS graph.
        const auto frame="mv_journal_odom_"+boot_;
        Transform link;link.header.frame_id=odom_frame_;link.child_frame_id=frame;
        link.transform=tf2::toMsg(rigid(next.pose).inverse());
        if(!tf_->setTransform(link,"private-journal-bridge",true)) throw std::runtime_error("cannot install private odom");
        if(historical_tf_) {
            if(!historical_tf_->setTransform(link,"private-journal-bridge",true))
                throw std::runtime_error("cannot install historical private odom");
            historical_pose_=std::make_unique<pose_utils::GetPoseHelper>(historical_tf_.get(),base_frame_,frame);
        }
        if (!physical_pose_helper_) physical_pose_helper_ = std::move(pose_helper_);
        pose_helper_ = std::make_unique<pose_utils::GetPoseHelper>(tf_.get(), base_frame_, frame);
        bridge_=next;
    }
    static void planar(const Transform& tf) {
        const auto& v=tf.transform.translation;const auto& q=tf.transform.rotation;
        for(auto n:{v.x,v.y,v.z,q.x,q.y,q.z,q.w}) if(!std::isfinite(n)) throw std::invalid_argument("nonfinite witness TF");
        if(std::abs(q.x)>1e-4 || std::abs(q.y)>1e-4 ||
           std::abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)>1e-6) throw std::invalid_argument("unsupported nonplanar witness");
    }
    static senior_motion_estimation::scan_matching::LaserScan pair_scan(const Scan& s) {
        return {rclcpp::Time(s.header.stamp).seconds(),s.angle_min,s.angle_increment,s.range_min,s.range_max,
                std::vector<double>(s.ranges.begin(),s.ranges.end())};
    }
    //Compatible: the old stationary fixture protocol remains distinct from
    // a matcher-confirmed reanchor and cannot reset a source clock.
    void qualify_handoff(const Json& c, const std::string& id) {
        using namespace senior_motion_estimation::scan_matching;
        qualified_.reset();
        const auto d=json_u64(c,"through");
        if(mode_!="replay" || !d || d!=journal_.completed() || !journal_.cut_ready() || !graph_ || !basis_
           || c.get<std::string>("map_id")!=map_id_ || json_u64(c,"content_generation")!=content_generation_
           || c.get<std::string>("owner_id")!=journal_.owner() || c.get<std::string>("reference_generation")!=reference_
           || !hex_id(id,32)) throw std::invalid_argument("handoff frontier or identity differs");
        const auto bytes=observation_unhex(c.get<std::string>("terminal_hex"),ObservationLedger::max_record_bytes);
        const auto record=decode_observation(bytes);
        if(record.sequence!=d || record.metadata!=last_context_ || observation_digest(bytes)!=terminal_digest_)
            throw std::invalid_argument("handoff terminal record differs");
        const auto meta=parse_json(record.metadata);
        const auto old=record.version>=3 ? projection(*stored_sweep(record,meta)) : uncdr<Scan>(record.scan);
        const auto odom=uncdr<Transform>(record.odom);
        const auto mount=uncdr<Transform>(observation_unhex(meta.get<std::string>("base_laser_cdr_hex"),4096));
        planar(odom);planar(mount);
        const auto old_pose=pose3(meta.get_child("raw_odom"));
        const auto old_stamp=json_u64(meta,"source_stamp_ns"),old_steady=json_u64(meta,"sampled_steady_ns");
        std::uint64_t stamp=old_stamp,steady=old_steady;
        const auto& witnesses=c.get_child("witnesses");
        if(witnesses.size()!=2 || mount.header.frame_id!=base_frame_ || mount.child_frame_id!=old.header.frame_id)
            throw std::invalid_argument("handoff needs two mounted observations");
        const auto reference=pair_scan(old);
        std::optional<HandoffPair> first;
        for(const auto& item:witnesses) {
            const auto& w=item.second;
            const auto scan=uncdr<Scan>(observation_unhex(w.get<std::string>("scan"),65536));
            const auto base=uncdr<Transform>(observation_unhex(w.get<std::string>("odom"),4096));
            const auto e=uncdr<Transform>(observation_unhex(w.get<std::string>("mount"),4096));
            planar(base);planar(e);
            const auto now=rclcpp::Time(scan.header.stamp).nanoseconds();
            const auto received=json_u64(w,"steady_ns");
            if(now<=0 || static_cast<std::uint64_t>(now)<=stamp || received<=steady ||
               std::abs((static_cast<double>(now)-old_stamp)-(static_cast<double>(received)-old_steady))>5e8 ||
               scan.header.frame_id!=old.header.frame_id || base.header.stamp!=scan.header.stamp ||
               e.header.stamp!=scan.header.stamp || base.header.frame_id!=odom_frame_ || base.child_frame_id!=base_frame_
               || e.header.frame_id!=base_frame_ || e.child_frame_id!=mount.child_frame_id)
                throw std::invalid_argument("handoff witness clock or frame differs");
            const auto& m=mount.transform;const auto& n=e.transform;
            const auto& a=m.rotation;const auto& b=n.rotation;
            if(std::hypot(std::hypot(m.translation.x-n.translation.x,m.translation.y-n.translation.y),m.translation.z-n.translation.z)>.002 ||
               std::abs(a.x*b.x+a.y*b.y+a.z*b.z+a.w*b.w)<.99999)
                throw std::invalid_argument("handoff mounting changed");
            const Pose fresh=physical_pose(base);
            if(std::hypot(fresh.x-old_pose.x,fresh.y-old_pose.y)>.03 ||
               std::abs(std::remainder(fresh.yaw-old_pose.yaw,2*M_PI))>M_PI/60)
                throw std::invalid_argument("handoff physical odometry outside local window");
            const auto result=match_handoff_pair(reference,pair_scan(scan),physical_pose(mount));
            if(!result.stationary) throw std::runtime_error("handoff pair: "+result.reason);
            if(first && (std::hypot(first->body_delta.x-result.body_delta.x,first->body_delta.y-result.body_delta.y)>
                         first->translation_error+result.translation_error ||
                         std::abs(first->body_delta.yaw-result.body_delta.yaw)>first->yaw_error+result.yaw_error))
                throw std::invalid_argument("handoff pairs disagree");
            if(first) {
                const Pose h=compose(compose(canonical(old_pose),result.body_delta),inverse(fresh));
                qualified_=Bridge{h,id,terminal_digest_,bridge_?bridge_->id:"",last_request_hash_,d,static_cast<std::uint64_t>(now)};
                qualification_deadline_=Steady::now()+std::chrono::seconds(1);
                const auto graph_pose=pose3(graph_->anchors.at(std::to_string(basis_->anchor_id)));
                qualified_map_odom_=compose(compose(graph_pose,inverse(pose3(basis_->raw_odom))),h);
            }
            first=result;stamp=now;steady=received;
        }
    }

    std::shared_ptr<const loc::StableIndex> match_index_;
    std::unique_ptr<loc::Matcher> matcher_;
    std::string attempt_, match_status_, match_source_, match_prediction_;
    Bytes match_proof_;
    TrackingConsistency tracking_;
    std::string tracking_source_;
    LocalConfirmation local_confirmation_;
    Bytes local_proof_;
    std::int64_t last_hit_stamp_ = 0;
    std::uint64_t last_checked_stamp_ = 0;

    Pose map_from_logical() const {
        const auto corrected = pose3(graph_->anchors.at(std::to_string(basis_->anchor_id)));
        return compose(corrected, inverse(pose3(basis_->raw_odom)));
    }

    void begin_match(const Json& command) {
        const auto id = command.get<std::string>("attempt");
        if (command.get<std::string>("owner_id")!=journal_.owner() ||
            command.get<std::string>("map_id")!=map_id_ ||
            json_u64(command,"content_generation")!=content_generation_ ||
            !managed_restore_ || !hex_id(id,32) || !journal_.cut_ready() || !graph_ || !basis_ ||
            !journal_.completed() || !hex_id(terminal_digest_,64) || !evidence_->cell_mode() ||
            (mode_!="live" && mode_!="replay" && mode_!="matching" && mode_!="lost"))
            throw std::logic_error("no verified localization target");
        mode_="matching";
        live_input_ = false;
        match_sample_={};
        last_match_stamp_ = 0;
        scan_filter_->clear();
        pending_sweeps_.clear();
        qualified_.reset();
        matcher_.reset();
        attempt_=id;
        match_status_="waiting";
        match_source_.clear();
        match_proof_.clear();
        // The owner is frozen until activation. Manual retries share only
        // this immutable index, never surviving candidates or odometry.
        if (!match_index_) {
            const auto& grid=*evidence_->raster().grid;
            const auto pixels=evidence_->persistent_pixels();
            loc::Map map{static_cast<int>(grid.extent.upper.x-grid.extent.lower.x),
                         static_cast<int>(grid.extent.upper.y-grid.extent.lower.y),
                         evidence_->resolution(),grid.origin.x,grid.origin.y,{}};
            map.cells.reserve(pixels.size());
            for(auto cell:pixels)
                map.cells.push_back(cell==4 ? loc::Cell::StableObstacle : loc::Cell::Unknown);
            RCLCPP_INFO(get_logger(), "Localization target: stable=%zu total=%zu",
                static_cast<std::size_t>(std::count(pixels.begin(), pixels.end(), 4)), pixels.size());
            match_index_=loc::StableIndex::build(std::move(map),terminal_digest_);
        }
        std::optional<loc::Seed> seed;
        if(const auto hint=command.get_child_optional("seed")) {
            const auto pose=pose3(*hint);
            seed=loc::Seed{{pose.x,pose.y,pose.yaw},1.0,M_PI/4};
        }
        // Use only the last authenticated pose in this graph. A second loss
        // before the first live sample has no new durable parent.
        const auto terminal=parse_json(last_context_);
        const auto previous=saved_bridge(terminal);
        auto raw=pose3(terminal.get_child("raw_odom"));
        if(previous) raw=compose(previous->pose,raw);
        const auto prior=compose(map_from_logical(),raw);
        matcher_=std::make_unique<loc::Matcher>(match_index_,loc::Config{},seed,
                                                loc::Pose{prior.x,prior.y,prior.yaw});
    }

    void match_sweep(const Json& command) {
        if(mode_!="matching" || !matcher_ || command.get<std::string>("attempt")!=attempt_)
            throw std::logic_error("inactive localization attempt");
        auto sample = std::move(match_sample_);
        match_status_="waiting";
        if (!sample) return;
        const auto& sweep = *sample;
        check_continuity(sweep,true);
        const rclcpp::Time stamp(sweep.header.stamp,get_clock()->get_clock_type());
        if (stamp.nanoseconds() <= last_match_stamp_) return;
        last_match_stamp_ = stamp.nanoseconds();
        const auto age=(now()-stamp).seconds();
        const auto wait=rclcpp::Duration::from_seconds(.15);
        if(age<0 || age>=1 || !tf_->canTransform(odom_frame_,base_frame_,stamp,wait) ||
            !tf_->canTransform(base_frame_,sweep.header.frame_id,stamp,wait)) return;
        const auto odom=tf_->lookupTransform(odom_frame_,base_frame_,stamp);
        const auto mount=tf_->lookupTransform(base_frame_,sweep.header.frame_id,stamp);
        planar(odom);
        check_projection_mount(sweep,mount);
        if(odom.header.stamp!=sweep.header.stamp || mount.header.stamp!=sweep.header.stamp)
            throw std::invalid_argument("missing exact localization TF");
        if(!match_source_.empty() && (match_source_!=sweep.raw.source || match_prediction_!=sweep.prediction_source))
            throw std::invalid_argument("localization source changed");
        match_source_=sweep.raw.source;
        match_prediction_=sweep.prediction_source;
        const auto raw=physical_pose(odom);
        loc::Frame frame{sweep.raw.circle,stamp.seconds(),{raw.x,raw.y,raw.yaw},{}};
        tf2::Transform body;
        tf2::fromMsg(mount.transform,body);
        const auto rays=view(sample,true,[&](double x,double y) {
            const auto p=body*tf2::Vector3(x,y,0);
            return Point{p.x(),p.y()};
        });
        for(const auto& ray:rays) if(ray.kind==BeamKind::hit) {
            const auto& p=*ray.endpoint_odom;
            frame.hits.push_back({p.x,p.y});
        }
        const auto deadline=Steady::now()+std::chrono::seconds(3);
        const auto result=matcher_->add(frame,[&] {return !rclcpp::ok() || Steady::now()>deadline;});
        RCLCPP_INFO(get_logger(),
            "Localization result: status=%d frames=%zu hits=%zu support=%zu score=%.5f separation=%.5f nodes=%zu age=%.3f",
            static_cast<int>(result.status), result.frames, frame.hits.size(), result.support,
            result.score, result.separation, result.nodes, (now()-stamp).seconds());
        if(result.status!=loc::Status::Confirming && result.status!=loc::Status::Confirmed &&
           result.status!=loc::Status::Ambiguous) {
            match_status_="failed";
            matcher_.reset();
            return;
        }
        auto proof=source_bytes(sample);
        for(const auto& tf:{cdr(odom),cdr(mount)}) proof.insert(proof.end(),tf.begin(),tf.end());
        const auto digest=hash_bytes(proof);
        match_proof_.insert(match_proof_.end(),digest.begin(),digest.end());
        if(result.frames<3) { match_status_="confirming"; return; }
        matcher_.reset();
        if(result.status!=loc::Status::Confirmed || (now()-stamp).seconds()>=1) {
            match_status_="failed";
            return;
        }
        const auto& p=result.candidate;
        qualified_map_odom_=compose(Pose{p.x,p.y,p.yaw},inverse(raw));
        const auto logical_from_odom=compose(inverse(map_from_logical()),qualified_map_odom_);
        const auto previous=saved_bridge(parse_json(last_context_));
        qualified_=Bridge{logical_from_odom,attempt_,terminal_digest_,previous?previous->id:"",
                          observation_digest(match_proof_),journal_.completed(),
                          static_cast<std::uint64_t>(stamp.nanoseconds()),true};
        match_status_="confirmed";
    }

    void release_match(const Json& command) {
        if(mode_!="matching" || command.get<std::string>("attempt")!=attempt_)
            throw std::logic_error("inactive localization attempt");
        matcher_.reset();
        qualified_.reset();
        match_status_="failed";
    }

    void activate_match(const Json& command) {
        if(mode_!="matching" || !qualified_ || !qualified_->reanchor ||
           command.get<std::string>("attempt")!=qualified_->id ||
           journal_.completed()!=qualified_->through || !journal_.cut_ready() ||
           std::abs(now().nanoseconds()-static_cast<std::int64_t>(qualified_->stamp))>=1'000'000'000)
            throw std::logic_error("stale localization confirmation");
        end_historical_tf();
        start_epoch(*qualified_);
        qualified_.reset();
        mode_="live";
    }

    void start_epoch(const Bridge& next) {
        install_bridge(next);
        evidence_->begin_epoch();
        // Retiring transient candidates may change the display revision.
        // Publish that exact cut before the client enables Nav2 or live scans.
        publish_raster(rclcpp::Time(static_cast<std::int64_t>(next.stamp),get_clock()->get_clock_type()));
        match_index_.reset();
        evidence_epoch_=next.id;
        // Let the SDK initialize its predicate with the first real sample of
        // this epoch, never by shifting the old clock or inventing a scan.
        first_measurement_=true;
        sdk_gate_calls_=sdk_gate_stamp_=0;
        tracking_ = {};
        last_hit_stamp_ = 0;
        last_checked_stamp_=0;
        local_confirmation_ = {};
        local_proof_.clear();
    }

    std::string journal_state(bool include_result=true) const {
        std::ostringstream out;
        out.imbue(std::locale::classic());out.precision(17);
        if(qualified_) out<<"{\"handoff_id\":"<<observation_text(qualified_->id)
            <<",\"handoff_stamp_ns\":"<<qualified_->stamp<<",\"map_from_odom\":["<<qualified_map_odom_.x<<','
            <<qualified_map_odom_.y<<','<<qualified_map_odom_.yaw<<"],";
        else out<<'{';
        if(!attempt_.empty())
            out << "\"graph\":" << published_graph_.value_or(0)
                << ",\"display\":" << published_version_.value_or(0)
                << ",\"attempt\":" << observation_text(attempt_) << ",\"match_status\":" << observation_text(match_status_) << ',';
        out << "\"version\":1,\"mode\":" << observation_text(mode_)
            << ",\"owner_id\":" << observation_text(journal_.owner()) << ",\"reference_generation\":" << observation_text(reference_) << ",\"map_id\":" << observation_text(map_id_)
            << ",\"content_generation\":" << content_generation_
            << ",\"cell_owner\":" << (evidence_->cell_mode()?"true":"false") << ",\"assigned\":" << journal_.assigned() << ",\"completed\":" << journal_.completed()
            << ",\"active_handoff\":" << observation_text(mode_=="live" && bridge_?bridge_->id:"")
            << ",\"gate_calls\":" << sdk_gate_calls_ << ",\"gate_seed_iterations\":" << sdk_seed_iterations_
            << ",\"acked\":" << journal_.acked() << ",\"poisoned\":" << (journal_.poisoned()?"true":"false")
            << ",\"last_result\":" << (include_result?last_result_:"null") << '}';return out.str();
    }
    void apply_continuation(const Json& metadata) {
        if(metadata.get<std::string>("backend")!="slam_toolbox-2.6.10"
            || metadata.get<std::string>("profile_digest")!=n10plus_geometry_profile.evidence_digest)
            throw std::invalid_argument("unsupported continuation backend/profile");
        const auto transform_bytes=observation_unhex(metadata.get<std::string>("base_laser_cdr_hex"),4096);
        const auto extrinsic=uncdr<geometry_msgs::msg::TransformStamped>(transform_bytes);
        if(extrinsic.header.frame_id!=base_frame_ || extrinsic.child_frame_id!=metadata.get<std::string>("laser_frame"))
            throw std::invalid_argument("continuation extrinsic frame");
        continuation_extrinsic_=extrinsic;
        const auto& context=metadata.get_child("continuation");
        if(context.get<int>("throttle_scans")!=throttle_scans_
            || json_u64(context,"minimum_time_interval_ns")!=static_cast<std::uint64_t>(minimum_time_interval_.nanoseconds())
            || context.get<double>("minimum_travel_distance")!=smapper_->getMapper()->getParamMinimumTravelDistance())
            throw std::invalid_argument("SDK gate parameters differ from durable continuation");
        sdk_gate_calls_=json_u64(context,"gate_calls");sdk_gate_stamp_=json_u64(context,"gate_stamp_ns");
        const auto gate_pose=json_pose(context.get_child("gate_pose"));
        sdk_gate_pose_={{gate_pose[0],gate_pose[1]},gate_pose[2]};
        if(!sdk_gate_calls_ || !sdk_gate_stamp_) throw std::invalid_argument("missing SDK gate continuation");
        if(context.get<int>("processor_type")!=static_cast<int>(slam_toolbox::PROCESS)
            || context.get<bool>("first_measurement")) throw std::invalid_argument("unsupported processor continuation");
        const auto pose=json_pose(context.get_child("reprocessing"));
        // Restore an authenticated saved transform; this is never a guessed new live pose.
        tf2::Quaternion rotation;rotation.setRPY(0,0,pose[2]);
        reprocessing_transform_=tf2::Transform(rotation,tf2::Vector3(pose[0],pose[1],0));
        processor_type_=slam_toolbox::PROCESS;first_measurement_=false;
        const auto basis=context.get_child_optional("basis");
        if(!basis) throw std::invalid_argument("continuation lacks raw basis");
        const auto raw=json_pose(basis->get_child("raw_odom"));
        const auto id=basis->get<int>("anchor_id");
        if(!graph_ || !graph_->anchors.count(std::to_string(id))) throw std::invalid_argument("basis not in loaded graph");
        basis_=BasisPin{id,{{raw[0],raw[1]},raw[2]}};
    }
    void restore_command(const Json& command) {
        if(journal_.assigned() || managed_restore_ || sdk_callback_seen_) throw std::logic_error("restore needs fresh owner");
        const auto map=command.get<std::string>("map_id");
        const auto generation=json_u64(command,"content_generation");
        if(map.empty() || map.size()>128) throw std::invalid_argument("map identity bounds");
        const auto prefix=command.get<std::string>("prefix");
        if(prefix.size()>4096) throw std::invalid_argument("prefix bounds");
        begin_historical_tf();
        Json context;std::uint64_t watermark=0;
        const auto& cut=command.get_child("cut");
        if(!prefix.empty()) {
            if((cut.get<int>("version")!=3 && cut.get<int>("version")!=4 && cut.get<int>("version")!=5) || cut.get<std::string>("map_id")!=map
                || json_u64(cut,"content_generation")!=generation || cut.get<bool>("poisoned"))
                throw std::invalid_argument("cut map generation/version");
            watermark=json_u64(cut,"watermark");
            if(!watermark || json_u64(cut,"assigned_through")!=watermark) throw std::invalid_argument("cut frontier");
            const auto runtime_path=prefix+".runtime";
            if(!std::filesystem::is_regular_file(std::filesystem::symlink_status(runtime_path))
                || std::filesystem::file_size(runtime_path)>runtime_budget_)
                throw std::invalid_argument("runtime file type/byte budget");
            const auto bytes=observation_unhex(cut.get<std::string>("context_hex"),8192);
            if(observation_digest(bytes)!=cut.get<std::string>("context_sha256")) throw std::invalid_argument("cut context hash");
            context=parse_json(std::string(bytes.begin(),bytes.end()));
            for(const auto& member:std::array<std::pair<const char*,const char*>,4>{{
                {"posegraph",".posegraph"},{"data",".data"},{"fixed",".fixed"},{"runtime",".runtime"}}}) {
                const auto digest=hash_file(prefix+member.second);
                if(observation_hex(digest.data(),digest.size())!=cut.get<std::string>(std::string("proof_sha256.")+member.first))
                    throw std::invalid_argument("cut graph/fixed proof");
            }
            const auto cp=decode_checkpoint(read_bytes(prefix+".fixed"));
            if (!cp.cell_layout()) throw std::invalid_argument("journal restore requires five-state checkpoint");
            if(context.get<std::string>("map_id")!=map || json_u64(context,"content_generation")!=generation
                || json_u64(context,"graph_after")!=cp.graph.sequence || json_u64(context,"evidence_after")!=cp.evidence_revision
                || context.get<std::string>("owner_id")!=cut.get<std::string>("owner_id")
                || context.get<std::string>("reference_generation")!=cp.graph.reference_generation
                || cut.get<std::string>("reference_generation")!=cp.graph.reference_generation
                || !replayable_terminal(context))
                throw std::invalid_argument("cut context differs from frozen evidence");
            const auto write = checked_write(context);
            if (write) {
                if (!cp.graph.anchors.count(std::to_string(write->anchor))
                    || cp.graph.anchor_digest != context.get<std::string>("anchor_digest"))
                    throw std::invalid_argument("cut map write differs from frozen graph");
            }
            const auto saved_epoch=context.get<std::string>("evidence_epoch_id");
            // Validate the entire bounded window before the SDK can replace its mapper.
            CellRuntimeBinding binding{map,generation,watermark,cut.get<std::string>("proof_sha256.fixed"),saved_epoch};
            // A refusal commits no scan and can be the first record after upgrade.
            if (!context.get<int>("fixed_status")) binding.scored = write && scores_surfaces(write->version);
            auto runtime_candidate=MappingEvidence::restore_checkpoint(cp,cp.graph,read_bytes(runtime_path),
                binding,runtime_budget_);
            if ((context.get<int>("fixed_status") || context.count("map_write")) &&
                (cp.graph.anchors.size() != json_u64(context,"sdk_anchor_count")
                 || cp.graph.anchor_digest != context.get<std::string>("anchor_digest")
                 || runtime_candidate->persistent_revision() != json_u64(context,"persistent_after")))
                throw std::invalid_argument("terminal cut differs from SDK or runtime");
            const auto request=std::make_shared<slam_toolbox::srv::DeserializePoseGraph::Request>();
            const auto response=std::make_shared<slam_toolbox::srv::DeserializePoseGraph::Response>();
            request->filename=prefix;request->match_type=request->START_AT_FIRST_NODE;
            mode_="replay";managed_restore_=true;
            if(!deserializePoseGraphCallback(std::make_shared<rmw_request_id_t>(),request,response)
                || !fixed_ || legacy_ || !graph_) throw std::runtime_error("native baseline restore failed");
            reference_=cp.graph.reference_generation;graph_->reference_generation=reference_;graph_->sequence=cp.graph.sequence;
            evidence_epoch_=saved_epoch;
            evidence_=std::move(runtime_candidate);
            const auto pixels=cp.format_version==5 ? cp.packed_cells : evidence_->persistent_pixels();
            if(observation_digest(pixels)!=cut.get<std::string>("proof_sha256.fixed_grid"))
                throw std::invalid_argument("cut raster proof");
            if(persistent_state_digest()!=context.get<std::string>("persistent_state_sha256"))
                throw std::invalid_argument("cut persistent state differs from continuation");
            const auto restored_bridge=saved_bridge(context);
            if(cut.get<int>("version")!=(restored_bridge?(restored_bridge->reanchor?5:4):3)) throw std::invalid_argument("cut bridge version");
            if(restored_bridge && (restored_bridge->through>=watermark || restored_bridge->stamp>=json_u64(context,"source_stamp_ns")))
                throw std::invalid_argument("cut bridge frontier");
            bridge_=restored_bridge;
            terminal_digest_=command.get<std::string>("terminal_sha256","");
            if ((restored_bridge || context.count("algorithm_version") || context.count("map_write") || context.get<int>("fixed_status"))
                && (!hex_id(terminal_digest_,64) || cut.get<std::string>("record_sha256")!=terminal_digest_))
                throw std::invalid_argument("cut terminal digest differs");
            apply_continuation(context);
            last_context_=std::string(bytes.begin(),bytes.end());
            last_continuation_=continuation();
        } else {
            if(cut.data()!="null" || !cut.empty() || graph_) throw std::invalid_argument("empty restore must be empty");
            managed_restore_=true;mode_="replay";
        }
        map_id_=map;content_generation_=generation;
        restored_watermark_=watermark;journal_.restore_frontier(watermark,prefix.empty()?boot_:cut.get<std::string>("owner_id"));
        if(graph_) {
            published_version_.reset();published_graph_.reset();publish_raster(now());
            publish_observation("journal_restore_ready",0,false,0,0,nullptr);
        }
        scan_filter_->clear(); pending_sweeps_.clear();
        if(!prefix.empty()) {
            tf_->clear();
            if(bridge_) install_bridge(*bridge_);
            if(!continuation_extrinsic_ || !tf_->setTransform(*continuation_extrinsic_,"observation-continuation",true))
                throw std::runtime_error("restore extrinsic missing");
        }
    }
    static std::string json_string(const Json& tree) {
        std::ostringstream out;boost::property_tree::write_json(out,tree,false);return out.str();
    }
    void verify_rejection(const Json& m) const {
        const auto& pin = m.get_child("continuation.basis");
        const auto raw = json_pose(pin.get_child("raw_odom"));
        const auto gate = json_pose(m.get_child("continuation.gate_pose"));
        if (!graph_ || !basis_ || fixed_rejection_.empty()
            || graph_->sequence != json_u64(m,"graph_after")
            || graph_->anchors.size() != json_u64(m,"sdk_anchor_count")
            || evidence_->evidence_revision() != json_u64(m,"evidence_after")
            || evidence_->persistent_revision() != json_u64(m,"persistent_after")
            || basis_->anchor_id != pin.get<int>("anchor_id")
            || raw != std::array<double,3>{basis_->raw_odom.translation.x,basis_->raw_odom.translation.y,basis_->raw_odom.yaw}
            || sdk_addscan_entered_ != m.get<bool>("sdk_addscan_entered")
            || sdk_gate_stamp_ != json_u64(m,"continuation.gate_stamp_ns")
            || std::abs(gate[0]-sdk_gate_pose_.translation.x)>1e-8
            || std::abs(gate[1]-sdk_gate_pose_.translation.y)>1e-8
            || std::abs(std::remainder(gate[2]-sdk_gate_pose_.yaw,2*M_PI))>1e-8)
            throw std::runtime_error("SDK or fixed rejection continuation differs");
    }

    void replay_record(std::uint64_t sequence,const Bytes& bytes) {
        const auto value=decode_observation(bytes);
        if(value.sequence!=sequence) throw std::invalid_argument("record sequence envelope");
        const auto metadata=parse_json(value.metadata);
        if(!replayable_terminal(metadata) || metadata.get<std::string>("profile_digest")!=n10plus_geometry_profile.evidence_digest)
            throw std::invalid_argument("tainted/unsupported observation cannot replay");
        const auto record_map=metadata.get<std::string>("map_id",map_id_);
        if(record_map!=map_id_ || json_u64(metadata,"content_generation")!=content_generation_)
            throw std::invalid_argument("record content generation");
        const auto origin=metadata.get<std::string>("owner_id");
        if(origin.size()!=36 || origin.find_first_not_of("0123456789abcdef-")!=std::string::npos)
            throw std::invalid_argument("record stream owner");
        if(!journal_.assigned() && sequence==1) {
            journal_.restore_frontier(0,origin);
            reference_=metadata.get<std::string>("reference_generation");
        }
        if(metadata.get<std::string>("reference_generation")!=reference_)
            throw std::invalid_argument("record reference generation differs");
        if(origin!=journal_.owner()) throw std::invalid_argument("record belongs to another content stream");
        const auto digest=observation_digest(bytes);
        if(sequence<=restored_watermark_) return;
        if(sequence<=journal_.completed()) {
            if(!replay_hashes_.count(sequence) || replay_hashes_.at(sequence)!=digest)
                throw std::invalid_argument("replay retry differs/expired");
            return;
        }
        if(journal_.completed()==std::numeric_limits<std::uint64_t>::max() || sequence!=journal_.completed()+1)
            throw std::invalid_argument("replay gap");
        const auto record_epoch=metadata.get<std::string>("evidence_epoch_id");
        const auto next_bridge=saved_bridge(metadata);
        const bool changed=next_bridge && (!bridge_ || next_bridge->id!=bridge_->id);
        const bool reanchor=changed && next_bridge->reanchor;
        if(record_epoch.empty() || (sequence!=1 && (record_epoch!=evidence_epoch_)!=reanchor))
            throw std::invalid_argument("unconfirmed evidence runtime epoch transition");
        if((value.version<3 && (bool(next_bridge)!=(value.version==2) || reanchor)) || (bridge_&&!next_bridge))
            throw std::invalid_argument("journal bridge version");
        if(changed) {
            if(next_bridge->through!=sequence-1 || next_bridge->previous!=(bridge_?bridge_->id:"")
                || next_bridge->parent!=terminal_digest_ || next_bridge->stamp>=json_u64(metadata,"source_stamp_ns"))
                throw std::invalid_argument("journal bridge predecessor differs");
            if(reanchor) {
                begin_historical_tf();
                evidence_->begin_epoch();
            }
            install_bridge(*next_bridge);
        } else if(next_bridge && next_bridge->json()!=bridge_->json()) throw std::invalid_argument("journal bridge changed");
        evidence_epoch_=record_epoch;
        const auto sweep=stored_sweep(value,metadata);
        const auto scan=std::make_shared<Scan>(sweep ? projection(*sweep) : uncdr<Scan>(value.scan));
        const auto odom=uncdr<geometry_msgs::msg::TransformStamped>(value.odom);
        const auto laser=uncdr<geometry_msgs::msg::TransformStamped>(value.laser);
        if(odom.header.frame_id!=odom_frame_ || odom.child_frame_id!=base_frame_
            || laser.header.frame_id!=odom_frame_ || laser.child_frame_id!=scan->header.frame_id
            || odom.header.stamp!=scan->header.stamp || laser.header.stamp!=scan->header.stamp)
            throw std::invalid_argument("record exact TF identity");
        const auto extrinsic=uncdr<geometry_msgs::msg::TransformStamped>(observation_unhex(metadata.get<std::string>("base_laser_cdr_hex"),4096));
        if(extrinsic.header.frame_id!=base_frame_ || extrinsic.child_frame_id!=scan->header.frame_id)
            throw std::invalid_argument("record installation extrinsic");
        // Authenticate identities/stamps above; validate physical consistency below.
        // TF2's matrix/quaternion roundtrip is not a byte-preserving decoder.
        const auto checked_transform=[](const auto& message) {
            const auto& t=message.transform.translation;const auto& q=message.transform.rotation;
            for(double number:{t.x,t.y,t.z,q.x,q.y,q.z,q.w})
                if(!std::isfinite(number)) throw std::invalid_argument("nonfinite durable TF");
            const double norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
            if(std::abs(norm-1)>64*std::numeric_limits<double>::epsilon())
                throw std::invalid_argument("nonunit durable TF rotation");
        };
        for(const auto* transform:{&odom,&laser,&extrinsic}) checked_transform(*transform);
        if(!historical_tf_ || !historical_tf_->setTransform(odom,"observation-journal",false)
            || !historical_tf_->setTransform(extrinsic,"observation-journal",true))
            throw std::runtime_error("record TF insertion failed");
        const auto sampled=json_u64(metadata,"sampled_steady_ns");
        processing_=prepare_observation(*scan,sampled,true,sweep);
        if (sweep.terrain && (json_u64(metadata,"depth_generation")!=sweep.terrain->generation ||
            json_u64(metadata,"depth_through_ns")!=processing_->depth_through ||
            json_u64(metadata,"map_write_version")!=current_map_write_version))
            throw std::invalid_argument("terrain replay frontier differs");
        const auto same_physical_transform=[&](const auto& reconstructed,const auto& original) {
            if(reconstructed.header!=original.header || reconstructed.child_frame_id!=original.child_frame_id)
                throw std::invalid_argument("record reconstructed TF identity/time differs");
            checked_transform(reconstructed);
            const auto near=[](double a,double b) {
                return std::abs(a-b)<=64*std::numeric_limits<double>::epsilon()*std::max({1.0,std::abs(a),std::abs(b)});
            };
            const auto& a=reconstructed.transform;const auto& b=original.transform;
            if(!near(a.translation.x,b.translation.x) || !near(a.translation.y,b.translation.y) || !near(a.translation.z,b.translation.z))
                throw std::invalid_argument("record TF physical translation differs");
            const double sign=a.rotation.x*b.rotation.x+a.rotation.y*b.rotation.y+a.rotation.z*b.rotation.z+a.rotation.w*b.rotation.w<0?-1:1;
            if(!near(a.rotation.x,sign*b.rotation.x) || !near(a.rotation.y,sign*b.rotation.y)
                || !near(a.rotation.z,sign*b.rotation.z) || !near(a.rotation.w,sign*b.rotation.w))
                throw std::invalid_argument("record TF physical rotation differs");
        };
        same_physical_transform(uncdr<geometry_msgs::msg::TransformStamped>(processing_->odom),odom);
        same_physical_transform(processing_->laser_tf,laser);
        same_physical_transform(processing_->base_laser_tf,extrinsic);
        if(processing_->stamp!=json_u64(metadata,"source_stamp_ns")) throw std::invalid_argument("record source time");
        const auto raw=json_pose(metadata.get_child("raw_odom"));
        if(std::abs(raw[0]-processing_->raw.translation.x)>1e-9 || std::abs(raw[1]-processing_->raw.translation.y)>1e-9
            || std::abs(raw[2]-processing_->raw.yaw)>1e-9) throw std::invalid_argument("record raw TF pose differs");
        // Consume exactly the authenticated original values, never the recomposed
        // lookup's rounded coordinates. SDK acceptance and every fixed proof stay exact.
        processing_->scan=value.scan;processing_->odom=value.odom;processing_->laser=value.laser;
        processing_->laser_tf=laser;processing_->base_laser_tf=extrinsic;
        if (sweep) processing_->rays=circle_rays(sweep,laser);
        processing_->raw={{raw[0],raw[1]},raw[2]};
        processing_replay_=true;
        registered_.reset();sdk_addscan_entered_=false;sdk_raw_=processing_->raw;fixed_status_=4;
        try {
            const bool rejected = metadata.get<int>("fixed_status") != 0;
            processing_->write = checked_write(metadata);
            const bool registered = metadata.get<bool>("sdk_registered");
            fixed_rejection_.clear();
            if ((rejected || processing_->write) && (json_u64(metadata,"graph_before") != processing_->graph_before
                || json_u64(metadata,"evidence_before") != processing_->evidence_before
                || json_u64(metadata,"persistent_before") != processing_->persistent_before
                || (rejected && json_u64(metadata,"continuation.gate_calls") != (reanchor ? 1 : sdk_gate_calls_ + 1))))
                throw std::runtime_error("fixed predecessor differs");
            if(registered || (metadata.count("fixed_protocol") && metadata.get<bool>("sdk_addscan_entered"))) {
                if(!tf_->setTransform(extrinsic,"observation-journal-installation",true))
                    throw std::runtime_error("record SDK installation TF insertion failed");
                const auto logical=canonical({raw[0],raw[1],raw[2]});karto::Pose2 pose(logical.x,logical.y,logical.yaw);auto* laser_model=getLaser(scan);
                if(!laser_model) throw std::runtime_error("replay laser unavailable");
                // The first durable source is the known original PROCESS frame, not localization.
                processor_type_=slam_toolbox::PROCESS;first_measurement_=false;
                const bool accepted = addScan(laser_model,scan,pose) != nullptr;
                if (accepted != registered || registered_.has_value() != registered
                    || (registered_ && registered_->anchor_id != metadata.get<int>("sdk_unique_id")))
                    throw std::runtime_error("SDK replay acceptance differs");
                if (registered_) basis_=registered_;
            }
            if (metadata.count("fixed_protocol")) interrupt_missing_circles();
            if (processing_->write) {
                const auto raw_basis = json_pose(metadata.get_child("continuation.basis.raw_odom"));
                if (!basis_ || raw_basis != std::array<double,3>{basis_->raw_odom.translation.x,
                        basis_->raw_odom.translation.y, basis_->raw_odom.yaw})
                    throw std::runtime_error("map write basis differs");
            }
            consume_scan(*scan,sampled);
            if (processing_->write && (evidence_->evidence_revision() != json_u64(metadata,"evidence_after")
                || evidence_->persistent_revision() != json_u64(metadata,"persistent_after")))
                throw std::runtime_error("map write revision differs");
            if (fixed_status_ != metadata.get<int>("fixed_status")
                || fixed_rejection_ != metadata.get<std::string>("fixed_rejection",""))
                throw std::runtime_error("fixed replay outcome differs");
            if (rejected) verify_rejection(metadata);
            if((registered_.has_value())!=metadata.get<bool>("sdk_registered")) throw std::runtime_error("replay terminal differs");
            if(!graph_ || graph_->anchor_digest!=metadata.get<std::string>("anchor_digest"))
                throw std::runtime_error("SDK replay anchor table differs");
            if(persistent_state_digest()!=metadata.get<std::string>("persistent_state_sha256"))
                throw std::runtime_error("persistent replay state differs: runtime continuation unavailable");
            apply_continuation(metadata);
            last_context_=value.metadata;last_continuation_=continuation();
            terminal_digest_=digest;replay_hashes_.emplace(sequence,digest);journal_.replay_completed(sequence);
            if (replay_hashes_.size() > ObservationLedger::max_records) replay_hashes_.erase(replay_hashes_.begin());
            if(graph_) publish_observation("journal_replayed",processing_->stamp,registered_.has_value(),scan->ranges.size(),0,nullptr);
            processing_.reset();processing_replay_=false;
        } catch(...) { journal_.poison();mode_="failed";processing_.reset();processing_replay_=false;throw; }
    }
    void replay_command(const Json& command) {
        if(mode_!="replay" || journal_.poisoned()) throw std::logic_error("not a clean replay owner");
        std::vector<std::pair<std::uint64_t,Bytes>> records;Bytes proof;std::size_t total=0;
        for(const auto& item:command.get_child("records")) {
            if(records.size()>=128) throw std::length_error("replay batch count");
            const auto sequence=json_u64(item.second,"sequence");
            auto bytes=observation_unhex(item.second.get<std::string>("payload_hex"),ObservationLedger::max_record_bytes);
            if(!records.empty() && sequence!=records.back().first+1) throw std::invalid_argument("batch sequence gap");
            total+=bytes.size();if(total>ObservationLedger::max_record_bytes) throw std::length_error("replay batch bytes");
            observation_integer(proof,sequence,8);observation_integer(proof,bytes.size(),4);proof.insert(proof.end(),bytes.begin(),bytes.end());
            records.emplace_back(sequence,std::move(bytes));
        }
        if(records.empty() || observation_digest(proof)!=command.get<std::string>("batch_sha256")) throw std::invalid_argument("replay batch proof");
        for(const auto& record:records) replay_record(record.first,record.second);
    }
    void prime_live_gate() {
        if(!sdk_gate_calls_) return;
        //Compatible: Humble 2.6.10 keeps predicate state in function statics.
        // Restore that predicate through its own method, without addScan, DDS,
        // new observations, or a changed graph. The seed is an actual durable
        // last SDK-entered raw pose/stamp; helper returns are not accept receipts.
        if(sdk_callback_seen_ || throttle_scans_<=0) throw std::logic_error("SDK gate already used");
        const auto modulus=static_cast<std::uint64_t>(throttle_scans_);
        const auto count=sdk_gate_calls_<5?sdk_gate_calls_:5+(sdk_gate_calls_-5)%modulus;
        if(count>4096) throw std::length_error("SDK gate restore bound");
        const auto seed=std::make_shared<Scan>();
        seed->header.stamp=rclcpp::Time(static_cast<std::int64_t>(sdk_gate_stamp_),get_clock()->get_clock_type());
        seed->header.frame_id=continuation_extrinsic_?continuation_extrinsic_->child_frame_id:"";
        const karto::Pose2 pose(sdk_gate_pose_.translation.x,sdk_gate_pose_.translation.y,sdk_gate_pose_.yaw);
        const auto digest=graph_?graph_->anchor_digest:"";
        const auto evidence=evidence_->evidence_revision();
        first_measurement_=true;
        for(std::uint64_t i=0;i<count;++i) (void)shouldProcessScan(seed,pose);
        sdk_seed_iterations_=count;
        if(first_measurement_ || !refresh_graph() || graph_->anchor_digest!=digest || evidence_->evidence_revision()!=evidence) {
            journal_.poison();mode_="failed";throw std::runtime_error("SDK predicate seed changed graph/evidence");
        }
    }
    void journal_command(const std::string& text) {
        std::lock_guard<OwnerGate> lock(gate_);std::string id, operation;bool success=false, cache_new=false;std::string error;
        try {
            const auto command=parse_json(text);id=command.get<std::string>("request_id");
            if(id.empty() || id.size()>128 || (command.get<int>("version")!=1 && command.get<int>("version")!=2)) throw std::invalid_argument("command identity/version");
            const auto digest=observation_digest(Bytes(text.begin(),text.end()));
            if(id==last_request_id_) {
                if(digest!=last_request_hash_) throw std::invalid_argument("request ID reused with different body");
                std_msgs::msg::String result;result.data=cached_result_;journal_result_->publish(result);return;
            }
            last_request_id_=id;last_request_hash_=digest;cache_new=true;
            const auto op=command.get<std::string>("op");operation=op;
            if(op=="restore") restore_command(command);
            else if(op=="replay") { qualified_.reset();replay_command(command); }
            else if(op=="begin_match") begin_match(command);
            else if(op=="match_sweep") match_sweep(command);
            else if(op=="activate_match") activate_match(command);
            else if(op=="release_match") release_match(command);
            else if(op=="qualify_handoff" && command.get<int>("version")==2) qualify_handoff(command,id);
            else if(op=="start_live") {
                if(mode_!="replay" || !journal_.cut_ready() || json_u64(command,"through")!=journal_.completed()
                    || command.get<std::string>("basis")!="continuous_odom_same_position") throw std::logic_error("live continuation not confirmed");
                if(journal_.completed() && (command.get<int>("version")!=2 || !qualified_ ||
                   command.get<std::string>("handoff_id","")!=qualified_->id || qualified_->through!=journal_.completed() || Steady::now()>qualification_deadline_))
                    throw std::invalid_argument("missing witnessed handoff");
                prime_live_gate();
                scan_filter_->clear(); pending_sweeps_.clear();
                if(continuation_extrinsic_) {
                    tf_->clear();
                    if(!tf_->setTransform(*continuation_extrinsic_,"observation-continuation",true))
                        throw std::runtime_error("live extrinsic installation failed");
                }
                if(qualified_) install_bridge(*qualified_);
                end_historical_tf();
                qualified_.reset();mode_="live";
            } else throw std::invalid_argument("unknown journal command");
            last_request_id_=id;last_request_hash_=digest;success=true;
        } catch(const std::exception& failure) {error=failure.what();
            if(managed_restore_ && journal_.assigned()==0 && mode_=="replay") {journal_.poison();mode_="failed";}
            if(managed_restore_ && (processing_ || journal_.poisoned() || (mode_=="replay" && operation=="replay"))) {journal_.poison();mode_="failed";processing_.reset();}
        }
        std::ostringstream result;result<<"{\"request_id\":"<<observation_text(id)<<",\"success\":"<<(success?"true":"false")
            <<",\"error\":"<<observation_text(error)<<",\"state\":"<<journal_state(false)<<'}';
        // journal_state embeds the previous result, so do not recursively retain it.
        last_result_=result.str();if(cache_new) cached_result_=last_result_;std_msgs::msg::String message;message.data=last_result_;journal_result_->publish(message);
    }


    template <class Message>
    static Bytes cdr(const Message& value) {
        // CDR writers may skip alignment bytes. Learn the required capacity
        // per message type, then serialize into known zeroed storage. Never
        // persist a sizing pass or edit any bytes of a stored observation.
        static thread_local std::size_t capacity = 0;
        rclcpp::SerializedMessage buffer(capacity);
        rclcpp::Serialization<Message> codec;
        auto& raw = buffer.get_rcl_serialized_message();
        for (int pass = 0; pass < 2; ++pass) {
            const auto before = raw.buffer_capacity;
            const auto address = reinterpret_cast<std::uintptr_t>(raw.buffer);
            if (before) std::memset(raw.buffer, 0, before);
            raw.buffer_length = 0;
            codec.serialize_message(&value, &buffer);
            if (!raw.buffer_length || raw.buffer_length > ObservationLedger::max_record_bytes)
                throw std::length_error("observation CDR size");
            if (raw.buffer_capacity == before && raw.buffer_length <= before &&
                reinterpret_cast<std::uintptr_t>(raw.buffer) == address) {
                capacity = before;
                return Bytes(raw.buffer, raw.buffer + raw.buffer_length);
            }
        }
        throw std::runtime_error("CDR writer replaced preallocated storage");
    }
    static Scan projection(const Sweep& sweep) {
        Scan scan = sweep.projection;
        scan.header.frame_id = virtual_laser;
        return scan;
    }

    static Bytes source_bytes(const SweepInput& input) {
        return input.terrain ? cdr(*input.terrain) : cdr(*input);
    }

    static void validate_sweep(const SweepInput& input) {
        const auto& s=*input;
        const auto& raw = s.raw;
        const auto& scan = s.projection;
        const auto name = [](const std::string& value) {
            return !value.empty() && value.size() <= 128 &&
                std::all_of(value.begin(), value.end(), [](unsigned char c) { return c >= 32 && c < 127; });
        };
        if (!name(raw.source) || !name(s.prediction_source) || !name(raw.frame_id) ||
            !name(s.header.frame_id) || s.header.frame_id == raw.frame_id ||
            s.header.frame_id == virtual_laser || raw.frame_id == virtual_laser ||
            !raw.circle || !s.prediction_version || s.algorithm_version != (input.terrain ? 2 : 1) ||
            !(raw.end_time >= 1e-9 && raw.end_time < 2147483648.) ||
            std::llround(raw.end_time*1e9L) != rclcpp::Time(s.header.stamp).nanoseconds() ||
            scan.header != s.header || s.beams.empty() || s.beams.size() != raw.beams.size() ||
            s.beams.size() > 32800 || !lslidar_driver::supported_projection_bins(raw.projection_bins) ||
            scan.ranges.size() != raw.projection_bins || !scan.intensities.empty() ||
            scan.angle_min != static_cast<float>(-M_PI) ||
            scan.angle_increment != static_cast<float>(2*M_PI/raw.projection_bins) ||
            scan.angle_max != static_cast<float>(scan.angle_min +
                static_cast<double>(scan.ranges.size()-1)*scan.angle_increment) ||
            scan.range_min != 0 || scan.range_max != 100 || scan.time_increment != 0 || scan.scan_time != 0 ||
            std::any_of(scan.ranges.begin(), scan.ranges.end(), [](float r) {
                return !std::isnan(r) && !(r > 0 && r <= 100);
            })) throw std::invalid_argument("invalid compensated sweep identity or projection");
        Transform physical;
        physical.transform = s.body_from_sensor;
        if (!input.terrain) return planar(physical); //Compatible planar v1 only
        const auto& q=physical.transform.rotation;
        const auto& p=physical.transform.translation;
        if (!(std::abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)<1e-5) ||
            !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            throw std::invalid_argument("invalid terrain mount");
        validate_terrain(*input.terrain);
    }

    static std::string sweep_metadata(const Sweep& s) {
        const auto installation = cdr(s.body_from_sensor);
        std::ostringstream out;
        out << ",\"source\":" << observation_text(s.raw.source) << ",\"circle\":" << s.raw.circle
            << ",\"prediction_source\":" << observation_text(s.prediction_source)
            << ",\"prediction_version\":" << s.prediction_version
            << ",\"algorithm_version\":" << s.algorithm_version
            << ",\"body_frame\":" << observation_text(s.header.frame_id)
            << ",\"sensor_frame\":" << observation_text(s.raw.frame_id)
            << ",\"projection_bins\":" << s.raw.projection_bins
            << ",\"installation_hex\":" << observation_text(observation_hex(installation.data(), installation.size()));
        return out.str();
    }

    static SweepInput stored_sweep(const DecodedObservation& value, const Json& metadata) {
        if (value.version < 3) {
            //Compatible v1/v2 have no compensation identity.
            if (metadata.count("algorithm_version")) throw std::invalid_argument("record version mismatch");
            return {};
        }
        SweepInput s;
        if (value.version==4) s.terrain=std::make_shared<Terrain>(uncdr<Terrain>(value.scan));
        else s.legacy=std::make_shared<Sweep>(uncdr<Sweep>(value.scan)); //Compatible
        validate_sweep(s);
        if (metadata.get<std::string>("laser_frame") != virtual_laser ||
            json_u64(metadata,"source_stamp_ns") != static_cast<std::uint64_t>(rclcpp::Time(s->header.stamp).nanoseconds()) ||
            source_bytes(s).size() != value.scan.size())
            throw std::invalid_argument("record sweep stamp or size");
        if (metadata.get<std::string>("source") != s->raw.source ||
            json_u64(metadata,"circle") != s->raw.circle ||
            metadata.get<std::string>("prediction_source") != s->prediction_source ||
            json_u64(metadata,"prediction_version") != s->prediction_version ||
            json_u64(metadata,"algorithm_version") != s->algorithm_version ||
            metadata.get<std::string>("sensor_frame") != s->raw.frame_id ||
            metadata.get<std::string>("body_frame") != s->header.frame_id ||
            json_u64(metadata,"projection_bins") != s->raw.projection_bins ||
            uncdr<geometry_msgs::msg::Transform>(observation_unhex(
                metadata.get<std::string>("installation_hex"),256)) != s->body_from_sensor)
            throw std::invalid_argument("record compensation identity differs");
        return s;
    }

    bool epoch_boundary() const {
        return bridge_ && bridge_->reanchor && bridge_->through==journal_.completed();
    }

    void check_continuity(const Sweep& s, bool matching=false) const {
        if (last_context_ == "{}") return;
        const auto previous = parse_json(last_context_);
        const auto stamp = static_cast<std::uint64_t>(rclcpp::Time(s.header.stamp).nanoseconds());
        if (!matching && !epoch_boundary() && stamp <= json_u64(previous,"source_stamp_ns"))
            throw std::invalid_argument("non-increasing observation time");
        if (!previous.count("algorithm_version")) {
            //Compatible The old SDK sensor is physical. Keep its frame and
            // installation intact when adding the virtual sensor to the graph.
            if (previous.get<std::string>("laser_frame") != s.raw.frame_id)
                throw std::invalid_argument("physical sensor changed");
            return;
        }
        if (previous.get<std::string>("body_frame") != s.header.frame_id ||
            previous.get<std::string>("sensor_frame") != s.raw.frame_id ||
            json_u64(previous,"projection_bins") != s.raw.projection_bins ||
            uncdr<geometry_msgs::msg::Transform>(observation_unhex(previous.get<std::string>("installation_hex"),256)) != s.body_from_sensor ||
            (previous.get<std::string>("source") == s.raw.source && s.raw.circle <= json_u64(previous,"circle")))
            throw std::invalid_argument("installation changed or stale source circle");
    }

    void receive_sweep(SweepInput sweep) {
        std::lock_guard<OwnerGate> lock(gate_);
        if (journal_.poisoned()) return;
        if (mode_!="matching" && (mode_!="live" || !live_input_)) return;
        try {
            validate_sweep(sweep);
            if (sweep.terrain) {
                const auto mount=tf_->lookupTransform(sweep->header.frame_id,sweep->raw.frame_id,
                    rclcpp::Time(sweep->header.stamp,get_clock()->get_clock_type()));
                if (mount.transform!=sweep->body_from_sensor)
                    throw std::invalid_argument("terrain installation differs from acquisition TF");
            }
        }
        catch (const std::exception& e) {
            RCLCPP_WARN(get_logger(),"Skipped invalid circle: %s",e.what());
            return;
        }
        if (mode_ == "matching" && matcher_) {
            // The command consumes the newest sample exactly once. Only the
            // attempt identity crosses the process boundary, never the scan.
            match_sample_ = std::move(sweep);
            std_msgs::msg::String ready;
            ready.data = R"({"kind":"match_ready","attempt":)" + observation_text(attempt_) + "}";
            observation_pub_->publish(ready);
            return;
        }
        if (mode_ != "live" || !live_input_) return;
        try {
            if (managed_restore_ && graph_ && last_context_!="{}") {
                const auto previous=parse_json(last_context_);
                const auto prediction=epoch_boundary() ? match_prediction_ :
                    previous.get<std::string>("prediction_source",sweep->prediction_source);
                if (prediction!=sweep->prediction_source) {
                    mode_="lost";
                    publish_observation("localization_lost",0,false,0,0,nullptr);
                    return;
                }
            }
            check_continuity(*sweep);
            const rclcpp::Time stamp(sweep->header.stamp, get_clock()->get_clock_type());
            auto mount = tf_->lookupTransform(base_frame_, sweep->header.frame_id, stamp);
            check_projection_mount(*sweep,mount);
            mount.child_frame_id = virtual_laser;
            if (!tf_->setTransform(mount,"private-circle-end",true))
                throw std::runtime_error("SDK projection mount unavailable");
            // The original SDK filter waits for exact odometry. Retain the
            // actual message pointer so a repeated stamp can never splice scans.
            Scan::ConstSharedPtr scan = std::make_shared<Scan>(projection(*sweep));
            if (pending_sweeps_.size() >= 16) {
                RCLCPP_WARN(get_logger(),"Dropping oldest pending circle without exact TF");
                pending_sweeps_.pop_front();
            }
            pending_sweeps_.emplace_back(scan,std::move(sweep));
            scan_filter_->add(scan);
        } catch (const std::exception& error) {
            RCLCPP_WARN(get_logger(),"Rejected compensated sweep: %s",error.what());
        }
    }

    template<class ToOdom>
    static std::vector<GeometryBeam> view(const SweepInput& input,bool matching,ToOdom to_odom) {
        if (input.terrain) return terrain_view(*input.terrain,to_odom,matching);
        return sweep_geometry(*input,to_odom); //Compatible v1
    }

    std::vector<GeometryBeam> circle_rays(const SweepInput& sweep, const Transform& laser,
                                          bool matching=true) const {
        tf2::Transform odom_from_body;
        tf2::fromMsg(laser.transform, odom_from_body);
        if (bridge_) odom_from_body = rigid(bridge_->pose) * odom_from_body;
        return view(sweep,matching,[&](double x,double y) {
            const auto p = odom_from_body * tf2::Vector3(x,y,0);
            return Point{p.x(),p.y()};
        });
    }

    void check_projection_mount(const Sweep& sweep, const Transform& mount) const {
        planar(mount);
        if (!continuation_extrinsic_) return;
        tf2::Transform saved, current;
        tf2::fromMsg(continuation_extrinsic_->transform, saved);
        tf2::fromMsg(mount.transform, current);
        if (continuation_extrinsic_->child_frame_id != virtual_laser) {
            //Compatible Validate the original physical installation before
            // switching sensor models. Never publish the body as a laser.
            tf2::Transform installation;
            tf2::fromMsg(sweep.body_from_sensor, installation);
            current = current * installation;
        }
        if ((current.getOrigin()-saved.getOrigin()).length() > 1e-8 ||
            std::abs(saved.getRotation().dot(current.getRotation())) < 1-1e-12)
            throw std::invalid_argument("SDK projection installation changed");
    }

    PreparedObservation prepare_observation(const Scan& scan, std::uint64_t sampled, bool historical=false,
                                            SweepInput sweep={}) {
        if(sweep) check_continuity(*sweep);
        else if(last_context_!="{}" && parse_json(last_context_).get<std::string>("laser_frame")!=scan.header.frame_id)
            throw std::invalid_argument("observation sensor frame changed within content stream");
        if (scan.ranges.size() > 65536 || scan.intensities.size() > 65536 || scan.header.frame_id.size() > 4096)
            throw std::length_error("observation input bounds");
        const rclcpp::Time stamp(scan.header.stamp, get_clock()->get_clock_type());
        if (stamp.nanoseconds() <= 0) throw std::invalid_argument("invalid observation stamp");
        karto::Pose2 raw;
        auto* physical = historical ? historical_physical_.get()
            : (physical_pose_helper_ ? physical_pose_helper_.get() : pose_helper_.get());
        auto* buffer = historical ? historical_tf_.get() : tf_.get();
        if(!physical || !buffer) throw std::logic_error("historical TF was not initialized");
        if (!physical->getOdomPose(raw, scan.header.stamp)) throw std::runtime_error("exact odom unavailable");
        if (!std::isfinite(raw.GetX()) || !std::isfinite(raw.GetY()) || !std::isfinite(raw.GetHeading()))
            throw std::invalid_argument("nonfinite raw odom");
        const auto odom = buffer->lookupTransform(odom_frame_, base_frame_, stamp);
        auto laser = buffer->lookupTransform(odom_frame_, scan.header.frame_id, stamp);
        auto base_laser = buffer->lookupTransform(base_frame_, scan.header.frame_id, stamp);
        if (sweep && (odom.header.stamp != sweep->header.stamp || laser.header.stamp != sweep->header.stamp ||
                      base_laser.header.stamp != sweep->header.stamp))
            throw std::invalid_argument("missing circle-end odom");
        if (sweep) check_projection_mount(*sweep,base_laser);
        // Decode and validate the echoes before a live SDK mutation. During
        // replay use the stored transform after its physical proof is checked.
        auto rays = sweep && !historical ? circle_rays(sweep,laser) : std::vector<GeometryBeam>{};
        Bytes source;
        if (!historical) source = sweep ? source_bytes(sweep) : cdr(scan);
        std::uint64_t through=0;
        if (sweep.terrain) {
            std::uint64_t generation=0;
            if (!epoch_boundary() && last_context_!="{}") {
                const auto prior=parse_json(last_context_);
                if (prior.get<std::string>("prediction_source","")==sweep->prediction_source &&
                    prior.get<unsigned>("algorithm_version",0)==2) {
                    generation=json_u64(prior,"depth_generation");
                    through=json_u64(prior,"depth_through_ns");
                }
            }
            through=depth::advance_watermark(*sweep.terrain,generation,through);
        }
        return {std::move(source), cdr(odom), cdr(laser), std::move(laser), std::move(base_laser),
                anchor_pose(raw), sampled,
                static_cast<std::uint64_t>(stamp.nanoseconds()), graph_ ? graph_->sequence : 0,
                evidence_->evidence_revision(), evidence_->persistent_revision(), std::move(sweep), std::move(rays),{},{},through};
    }
    std::string continuation() const {
        std::ostringstream out;
        out.imbue(std::locale::classic()); out.precision(17);
        out << "{\"processor_type\":" << static_cast<int>(processor_type_)
            << ",\"first_measurement\":" << (first_measurement_ ? "true" : "false")
            << ",\"gate_calls\":" << sdk_gate_calls_ << ",\"gate_stamp_ns\":" << sdk_gate_stamp_
            << ",\"gate_pose\":[" << sdk_gate_pose_.translation.x << ',' << sdk_gate_pose_.translation.y << ',' << sdk_gate_pose_.yaw << ']'
            << ",\"throttle_scans\":" << throttle_scans_
            << ",\"minimum_time_interval_ns\":" << minimum_time_interval_.nanoseconds()
            << ",\"minimum_travel_distance\":" << smapper_->getMapper()->getParamMinimumTravelDistance()
            << ",\"reprocessing\":[" << reprocessing_transform_.getOrigin().x() << ','
            << reprocessing_transform_.getOrigin().y() << ',' << tf2::getYaw(reprocessing_transform_.getRotation()) << ']';
        if (bridge_) out << (bridge_->reanchor ? ",\"reanchor\":" : ",\"bridge\":") << bridge_->json();
        if (basis_) out << ",\"basis\":{\"anchor_id\":" << basis_->anchor_id << ",\"raw_odom\":["
                        << basis_->raw_odom.translation.x << ',' << basis_->raw_odom.translation.y << ',' << basis_->raw_odom.yaw << "]}";
        if (processing_) out << ",\"source_stamp_ns\":" << processing_->stamp
                             << ",\"sampled_steady_ns\":" << processing_->sampled;
        else if(last_context_!="{}") {
            const auto previous=parse_json(last_context_);
            out << ",\"source_stamp_ns\":" << json_u64(previous,"source_stamp_ns")
                << ",\"sampled_steady_ns\":" << json_u64(previous,"sampled_steady_ns");
        }
        out << '}'; return out.str();
    }
    std::string persistent_state_digest() const {
        auto cp=evidence_->capture_checkpoint();cp.cut_revision=0;
        return observation_digest(encode_checkpoint(cp));
    }
    std::string outcome_metadata(const std::string& error) {
        const auto& input = *processing_;
        const auto& physical_raw = bridge_ ? input.raw : sdk_raw_;
        const auto& extrinsic=input.base_laser_tf;
        continuation_extrinsic_=extrinsic;
        const auto extrinsic_bytes=cdr(extrinsic);
        std::size_t sdk_anchors = 0;
        {
            boost::mutex::scoped_lock sdk_lock(smapper_mutex_);
            for (const auto& sensor : smapper_->getMapper()->GetGraph()->GetVertices()) sdk_anchors += sensor.second.size();
        }
        std::ostringstream out;
        out.imbue(std::locale::classic()); out.precision(17);
        out << "{\"owner_id\":" << observation_text(journal_.owner())
            << ",\"map_id\":" << observation_text(map_id_) << ",\"content_generation\":" << content_generation_
            << ",\"reference_generation\":" << observation_text(reference_)
            << ",\"evidence_epoch_id\":" << observation_text(evidence_epoch_)
            << ",\"backend_boot_id\":" << observation_text(boot_)
            << ",\"backend\":\"slam_toolbox-2.6.10\",\"profile_id\":" << observation_text(n10plus_geometry_profile.profile_id)
            << ",\"profile_digest\":" << observation_text(n10plus_geometry_profile.evidence_digest)
            << (input.sweep ? sweep_metadata(*input.sweep) : "")
            << ",\"source_stamp_ns\":" << input.stamp
            << ",\"sampled_steady_ns\":" << input.sampled
            << ",\"sdk_addscan_entered\":" << (sdk_addscan_entered_ ? "true" : "false")
            << ",\"sdk_registered\":" << (registered_ ? "true" : "false")
            << ",\"sdk_unique_id\":" << (registered_ ? registered_->anchor_id : -1)
            << ",\"raw_odom\":[" << physical_raw.translation.x << ',' << physical_raw.translation.y << ',' << physical_raw.yaw << ']'
            << ",\"laser_frame\":" << observation_text(input.laser_tf.child_frame_id)
            << ",\"base_laser_cdr_hex\":" << observation_text(observation_hex(extrinsic_bytes.data(),extrinsic_bytes.size()))
            << ",\"sdk_callback_entered\":" << (processing_replay_?"false":"true")
            << ",\"receipted_replay\":" << (processing_replay_?"true":"false") << ",\"sdk_anchor_count\":" << sdk_anchors
            << ",\"anchor_digest\":" << observation_text(graph_?graph_->anchor_digest:"")
            << ",\"legacy\":" << (legacy_ ? "true" : "false")
            << ",\"fixed_protocol\":1,\"fixed_status\":" << fixed_status_;
        if (input.sweep.terrain)
            out << ",\"depth_generation\":" << input.sweep.terrain->generation
                << ",\"depth_through_ns\":" << input.depth_through;
        if (const auto& write = input.write) {
            out << ",\"map_write_version\":" << write->version << ",\"map_write\":{\"graph\":" << write->graph
                << ",\"anchor\":" << write->anchor << ",\"delta\":";
            if (const auto& delta = write->delta)
                out << '[' << delta->translation.x << ',' << delta->translation.y << ',' << delta->yaw << ']';
            else out << "\"none\"";
            out << '}';
        }
        out
            << (fixed_rejection_.empty() ? "" : ",\"fixed_rejection\":" + observation_text(fixed_rejection_))
            << ",\"graph_before\":" << input.graph_before << ",\"graph_after\":" << (graph_ ? graph_->sequence : 0)
            << ",\"evidence_before\":" << input.evidence_before << ",\"evidence_after\":" << evidence_->evidence_revision()
            << ",\"persistent_before\":" << input.persistent_before << ",\"persistent_after\":" << evidence_->persistent_revision()
            << ",\"persistent_state_sha256\":" << observation_text(persistent_state_digest())
            << ",\"error\":" << observation_text(error.substr(0, 256))
            << ",\"continuation\":" << continuation() << '}';
        return out.str();
    }
    void write_journal_cut(const std::string& prefix, std::uint64_t watermark) {
        std::ostringstream out;
        const auto terminal = parse_json(last_context_);
        out << '{';
        if (bridge_ || terminal.count("algorithm_version") || terminal.count("map_write") || terminal.get<int>("fixed_status"))
            out << "\"record_sha256\":" << observation_text(terminal_digest_) << ',';
        out << "\"version\":" << (map_id_.empty()?2:(bridge_?(bridge_->reanchor?5:4):3)) << ",\"owner_id\":" << observation_text(journal_.owner())
            << ",\"map_id\":" << observation_text(map_id_) << ",\"content_generation\":" << content_generation_
            << ",\"context_hex\":" << observation_text(observation_hex(reinterpret_cast<const unsigned char*>(last_context_.data()),last_context_.size()))
            << ",\"context_sha256\":" << observation_text(observation_digest(Bytes(last_context_.begin(),last_context_.end())))
            << ",\"watermark\":" << watermark << ",\"assigned_through\":" << journal_.assigned()
            << ",\"runtime_bytes\":" << runtime_bytes_ << ",\"runtime_freeze_ns\":" << runtime_freeze_ns_
            << ",\"runtime_encode_ns\":" << runtime_encode_ns_
            << ",\"acked_through\":" << journal_.acked() << ",\"poisoned\":false,\"reference_generation\":"
            << observation_text(reference_) << ",\"continuation\":" << last_continuation_ << ",\"proof_sha256\":{";
        bool first = true;
        for (const auto& member : std::array<std::pair<const char*, const char*>, 4>{{
            {"posegraph", ".posegraph"}, {"data", ".data"}, {"fixed", ".fixed"}, {"fixed_grid", ".fixed-grid"}}}) {
            if (!first) out << ','; first = false;
            const auto digest = hash_file(prefix + member.second);
            out << observation_text(member.first) << ":\"" << observation_hex(digest.data(), digest.size()) << '\"';
        }
        if(!map_id_.empty()) {
            const auto digest=hash_file(prefix+".runtime");
            out << ",\"runtime\":\"" << observation_hex(digest.data(),digest.size()) << '\"';
        }
        out << "}}";
        const auto text = out.str();
        write_bytes(prefix + ".journal-cut", Bytes(text.begin(), text.end()));
    }
    std::unique_ptr<MappingEvidence> evidence_ = std::make_unique<MappingEvidence>();
    std::optional<StableGraphCut> graph_;
    std::optional<BasisPin> basis_;
    std::optional<BasisPin> registered_;
    bool legacy_ = false;
    bool fixed_ = true;  // Fresh/cleared maps have a fixed cut before the first confirmed obstacle.
    std::optional<std::uint64_t> published_version_;
    std::optional<std::uint64_t> published_graph_;
    std::int64_t published_stamp_ns_ = 0;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr raster_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr cell_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr observation_pub_;

    std::uintptr_t mapper_identity() {
        boost::mutex::scoped_lock lock(smapper_mutex_);
        return reinterpret_cast<std::uintptr_t>(smapper_->getMapper());
    }

    bool refresh_graph() {
        Anchors anchors;
        {
            boost::mutex::scoped_lock lock(smapper_mutex_);
            const auto* sdk_graph = smapper_->getMapper()->GetGraph();
            if (!sdk_graph) {
                return false;
            }
            for (const auto& sensor : sdk_graph->GetVertices()) {
                for (const auto& entry : sensor.second) {
                    const auto* scan = entry.second->GetObject();
                    if (!scan || !anchors.emplace(std::to_string(scan->GetUniqueId()),
                                                  anchor_pose(scan->GetCorrectedPose())).second) {
                        throw std::runtime_error("invalid SDK vertex table");
                    }
                }
            }
        }
        if (anchors.empty()) {
            return false;
        }
        auto digest = anchor_digest(anchors);
        if (!graph_ || digest != graph_->anchor_digest) {
            StableGraphCut next{graph_ ? graph_->sequence + 1 : 1, reference_,
                                std::move(digest), std::move(anchors), std::nullopt};
            if (!evidence_->apply_graph(evidence_->revision(), next)) {
                throw std::logic_error("stable owner rejected its graph cut");
            }
            graph_ = std::move(next);
        }
        return true;
    }

    //Compatible: retain the standard Humble SerializePoseGraph response.
    bool serializePoseGraphCallback(
        const std::shared_ptr<rmw_request_id_t> header,
        const std::shared_ptr<slam_toolbox::srv::SerializePoseGraph::Request> request,
        std::shared_ptr<slam_toolbox::srv::SerializePoseGraph::Response> response) override {
        std::lock_guard<OwnerGate> lock(gate_);
        std::error_code receipt_error;
        std::filesystem::remove(request->filename + ".journal-cut", receipt_error);
        if (receipt_error || mode_=="matching" || mode_=="lost" || (bridge_ && journal_.completed()<=bridge_->through) || (evidence_->cell_mode() && !journal_.cut_ready())) {
            response->result = response->RESULT_FAILED_TO_WRITE_FILE;
            return true;
        }
        if (!fixed_) {
            return AsynchronousSlamToolbox::serializePoseGraphCallback(header, request, response);
        }
        try {
            std::filesystem::remove(request->filename + ".fixed-proof");
            if (!refresh_graph()) {
                throw std::runtime_error("fixed save requires its SDK graph");
            }
            // A corrected graph need not have a new scan. Keep the actual
            // observation time and publish the corrected cut under OwnerGate.
            if (evidence_->cell_mode() && mode_ == "live" && basis_ &&
                published_graph_ != graph_->sequence && last_context_ != "{}") {
                // A live local correction can be newer than the journal tail.
                // Supersede it at its original hit time, never at save time.
                const auto stamp = last_hit_stamp_ > 0 ? last_hit_stamp_ : static_cast<std::int64_t>(
                    json_u64(parse_json(last_context_), "source_stamp_ns"));
                publish_raster(rclcpp::Time(stamp, get_clock()->get_clock_type()));
                publish_observation("graph_correction", stamp, false, 0, 0, nullptr);
            }
            const auto watermark = journal_.completed();
            const auto running = evidence_->evidence_revision();
            const auto captured = evidence_->capture_checkpoint();
            const auto pixels = captured.format_version==5 ? captured.packed_cells : evidence_->persistent_pixels();
            const auto freeze_started=std::chrono::steady_clock::now();
            //Compatible: ordinary pre-journal SDK callers have no map/generation binding.
            // Their existing v2 receipt remains diagnostic, never a managed restore cut.
            const auto frozen_runtime = evidence_->cell_mode() && !map_id_.empty()
                ? std::optional<CellRuntimeCut>{evidence_->capture_runtime()} : std::nullopt;
            const auto freeze_finished=std::chrono::steady_clock::now();
            const auto fixed_bytes=encode_checkpoint(captured);
            const auto encode_started=std::chrono::steady_clock::now();
            const auto runtime_bytes = frozen_runtime
                ? frozen_runtime->encode({map_id_,content_generation_,watermark,observation_digest(fixed_bytes),evidence_epoch_},runtime_budget_)
                : Bytes{};
            const auto encode_finished=std::chrono::steady_clock::now();
            runtime_freeze_ns_=std::chrono::duration_cast<std::chrono::nanoseconds>(freeze_finished-freeze_started).count();
            runtime_encode_ns_=std::chrono::duration_cast<std::chrono::nanoseconds>(encode_finished-encode_started).count();
            runtime_bytes_=runtime_bytes.size();
            const bool serialized = AsynchronousSlamToolbox::serializePoseGraphCallback(header, request, response);
            if (!serialized) {
                response->result = response->RESULT_FAILED_TO_WRITE_FILE;
                return false;
            }
            if (response->result != response->RESULT_SUCCESS) {
                return serialized;
            }
            if (!refresh_graph() || graph_->sequence != captured.graph.sequence) {
                throw std::runtime_error("SDK anchors changed during serialization");
            }
            if ((evidence_->cell_mode() && (!journal_.cut_ready() || journal_.completed() != watermark)) || evidence_->evidence_revision() != running)
                throw std::runtime_error("observation cut changed during SDK serialization");
            write_fixed(request->filename, fixed_bytes, pixels);
            if(frozen_runtime) write_bytes(request->filename+".runtime",runtime_bytes);
            if(evidence_->cell_mode()) write_journal_cut(request->filename, watermark);
        } catch (const std::exception& error) {
            RCLCPP_WARN(get_logger(), "Stable checkpoint save: %s", error.what());
            response->result = response->RESULT_FAILED_TO_WRITE_FILE;
        }
        return true;
    }

    //Compatible: SDK load replaces the mapper. A rejected load that leaves
    // the existing mapper in place leaves the evidence session in place.
    bool deserializePoseGraphCallback(
        const std::shared_ptr<rmw_request_id_t> header,
        const std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Request> request,
        std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Response> response) override {
        std::lock_guard<OwnerGate> lock(gate_);
        std::error_code error;
        std::filesystem::remove(request->filename + ".restored", error);
        if (error) {
            RCLCPP_WARN(get_logger(), "Could not clear previous restore receipt: %s", error.message().c_str());
            return false;
        }
        if (evidence_->cell_mode() && journal_.assigned() != 0) {
            RCLCPP_WARN(get_logger(), "Restore requires a fresh journal owner");
            return false;
        }
        const auto before = mapper_identity();
        const bool accepted = AsynchronousSlamToolbox::deserializePoseGraphCallback(header, request, response);
        if (mapper_identity() != before) {
            graph_.reset();
            basis_.reset();
            registered_.reset();
            published_version_.reset();
            published_graph_.reset();
            evidence_ = MappingEvidence::historical_empty();
            reference_ = new_identity();
            fixed_ = false;
            legacy_ = true;
            try {
                if (!accepted || !refresh_graph()) {
                    return false;
                }
                const auto& prefix = request->filename;
                if (std::filesystem::exists(prefix + ".fixed") || std::filesystem::exists(prefix + ".fixed-proof")) {
                    const auto payload = read_bytes(prefix + ".fixed");
                    auto proof = read_bytes(prefix + ".fixed-proof");
                    // A fresh Python restore has three hashes; a direct SDK
                    // test may reuse the four-hash output of serialize_map.
                    if (proof.size() == 4 * SHA256_DIGEST_LENGTH) {
                        proof.resize(3 * SHA256_DIGEST_LENGTH);
                    }
                    if (proof != fixed_proof(prefix, payload)) {
                        throw std::invalid_argument("fixed payload and SDK files differ from restore proof");
                    }
                    const auto cp=decode_checkpoint(payload);
                    auto candidate = MappingEvidence::restore_checkpoint(cp, *graph_);
                    write_fixed(prefix, payload, cp.format_version==5 ? cp.packed_cells : candidate->persistent_pixels());
                    evidence_ = std::move(candidate);
                    fixed_ = true;
                    legacy_ = false;
                    publish_raster(now());
                }
                write_bytes(prefix + ".restored", fixed_ ? Bytes{'f', 'i', 'x', 'e', 'd'}
                                                          : Bytes{'s', 't', 'o', 'c', 'k'});
                publish_observation("restore", 0, false, 0, 0, nullptr);
            } catch (const std::exception& error) {
                RCLCPP_WARN(get_logger(), "Stable graph restore: %s", error.what());
                return false;
            }
        }
        return accepted;
    }

    //Compatible: the raw basis precedes any SDK reprocessing transform.
    karto::LocalizedRangeScan* addScan(
        karto::LaserRangeFinder* laser, const Scan::ConstSharedPtr& scan, karto::Pose2& odom) override {
        const auto predicate_pose = anchor_pose(odom);
        if(processing_ && bridge_) {
            const auto logical=canonical(pose3(processing_->raw));
            if(std::hypot(odom.GetX()-logical.x,odom.GetY()-logical.y)>1e-8 ||
               std::abs(std::remainder(odom.GetHeading()-logical.yaw,2*M_PI))>1e-8)
                throw std::runtime_error("SDK private odometry differs");
            odom=karto::Pose2(logical.x,logical.y,logical.yaw);
        }
        const auto raw = anchor_pose(odom);
        sdk_addscan_entered_ = true;
        sdk_raw_ = raw;
        sdk_gate_pose_=predicate_pose;sdk_gate_stamp_=static_cast<std::uint64_t>(rclcpp::Time(scan->header.stamp).nanoseconds());
        if (!bridge_ && processing_ && (std::abs(raw.translation.x - processing_->raw.translation.x) > 1e-9
            || std::abs(raw.translation.y - processing_->raw.translation.y) > 1e-9
            || std::abs(raw.yaw - processing_->raw.yaw) > 1e-9))
            throw std::runtime_error("odom changed after preflight");
        auto* committed = AsynchronousSlamToolbox::addScan(laser, scan, odom);
        if (committed) {
            boost::mutex::scoped_lock lock(smapper_mutex_);
            registered_ = BasisPin{committed->GetUniqueId(), raw};
        }
#ifdef MINIMAL_VEHICLE_JOURNAL_TESTING
        if (committed && fail_after_sdk_) {
            fail_after_sdk_ = false;
            throw std::runtime_error("injected failure after SDK graph mutation");
        }
#endif
        return committed;
    }

    void laserCallback(Scan::ConstSharedPtr scan) override {
        std::lock_guard<OwnerGate> lock(gate_);
        //Compatible Only standalone legacy fixtures use the raw SDK subscription.
        if (!sweep_sub_ && !terrain_sub_) return process_scan(scan, {});
        if (!live_input_) return;
        const auto it = std::find_if(pending_sweeps_.begin(), pending_sweeps_.end(),
            [&](const auto& pair) { return pair.first == scan; });
        if (it == pending_sweeps_.end()) return;
        auto sweep = std::move(it->second);
        pending_sweeps_.erase(it);
        process_scan(scan, std::move(sweep));
    }

    void publish_local_fit(const PreparedObservation& input, Point body, AnchorPose2D fit) {
        const auto& sweep = *input.sweep;
        const auto age = now().nanoseconds() - static_cast<std::int64_t>(input.stamp);
        if (age < 0 || age >= 1'000'000'000) return;
        const auto hits = std::count_if(input.rays.begin(), input.rays.end(),
            [](const auto& ray) { return ray.kind == BeamKind::hit; });
        const auto count = local_confirmation_.add(fit, body, input.stamp, sweep.raw.circle,
                                                    input.graph_before, sweep.raw.source);
        if (count == 1) local_proof_.clear();
        for (const auto* bytes : {&input.scan, &input.odom, &input.laser}) {
            const auto digest = hash_bytes(*bytes);
            local_proof_.insert(local_proof_.end(), digest.begin(), digest.end());
        }

        // Never replay the rejected circles into the graph. After three
        // independent fits, use the existing authenticated epoch transition
        // so the next physical observation can resume mapping safely.
        if (count == 3 && journal_.completed() && journal_.cut_ready()) {
            const auto proof = observation_digest(local_proof_);
            const auto physical = bridge_ ? compose(pose3(fit), bridge_->pose) : pose3(fit);
            const auto anchor = map_from_logical();
            const auto logical = compose(inverse(anchor), physical);
            // A newly restored bridge may not yet have a durable successor.
            // Chain to the authenticated journal tail, not the pending bridge.
            const auto previous = saved_bridge(parse_json(last_context_));
            const Bridge next{logical, proof.substr(0,32), terminal_digest_, previous ? previous->id : "",
                              proof, journal_.completed(), input.stamp, true};
            match_prediction_ = sweep.prediction_source;
            try {
                start_epoch(next);
            } catch (...) {
                journal_.poison();
                mode_ = "failed";
                publish_observation("journal_failed",input.stamp,false,0,0,nullptr);
                throw;
            }
            fit = {{anchor.x, anchor.y}, anchor.yaw};
        }
        publish_observation("local_correction", input.stamp, false, input.rays.size(), hits, nullptr, fit);
    }

    void process_scan(Scan::ConstSharedPtr scan, SweepInput sweep) {
        //Compatible: historical stock/v1/v2 owners have no incremental consumer.
        // They must never reserve unacknowledged journal entries or hit its budget.
        if(!evidence_->cell_mode()) {
            registered_.reset();sdk_addscan_entered_=false;fixed_status_=4;
            const auto sampled=std::chrono::duration_cast<std::chrono::nanoseconds>(Steady::now().time_since_epoch()).count();
            try {
                sdk_callback_seen_=true;AsynchronousSlamToolbox::laserCallback(scan);
                if(registered_) basis_=registered_;
                if(!legacy_) {
                    PreparedObservation input;
                    input.sweep=sweep;
                    input.laser_tf=tf_->lookupTransform(odom_frame_,scan->header.frame_id,rclcpp::Time(scan->header.stamp,get_clock()->get_clock_type()));
                    if (sweep) input.rays=circle_rays(sweep,input.laser_tf);
                    processing_=std::move(input);consume_scan(*scan,static_cast<std::uint64_t>(sampled));processing_.reset();
                }
                if(refresh_graph()) publish_observation("historical_scan",rclcpp::Time(scan->header.stamp).nanoseconds(),
                    registered_.has_value(),scan->ranges.size(),0,nullptr);
            } catch(const std::exception& error) {
                processing_.reset();RCLCPP_WARN(get_logger(),"Historical scan: %s",error.what());
            }
            return;
        }
        if (journal_.poisoned() || mode_ != "live") return;
        const auto sampled = std::chrono::duration_cast<std::chrono::nanoseconds>(Steady::now().time_since_epoch()).count();
        ObservationLedger::Entry* entry = nullptr;
        try {
            processing_ = prepare_observation(*scan, static_cast<std::uint64_t>(sampled),false,sweep);
            const auto& input = *processing_;
            if(managed_restore_ && last_context_!="{}") {
                const auto previous=parse_json(last_context_);
                if (bridge_ && input.stamp <= bridge_->stamp) { processing_.reset(); return; }
                if (!epoch_boundary()) {
                    const auto stamp = json_u64(previous,"source_stamp_ns");
                    const auto sampled_before = json_u64(previous,"sampled_steady_ns");
                    if (input.stamp < stamp || input.sampled < sampled_before) {
                        journal_.poison();
                        mode_ = "failed";
                        throw std::runtime_error("live source clock/steady epoch not confirmed");
                    }
                    if (input.stamp == stamp || input.sampled == sampled_before) {
                        processing_.reset();
                        return;
                    }
                }
            }
            // A rigid transform preserves length. Even with both endpoint
            // quantization errors this span cannot fit any SDK anchor lattice.
            for (const auto& beam : input.rays) {
                if (!beam.endpoint_odom) continue;
                if (std::hypot(beam.endpoint_odom->x - beam.origin_odom.x,
                               beam.endpoint_odom->y - beam.origin_odom.y)
                    > (max_ray_distance + 2) * evidence_->resolution())
                    throw std::length_error("ray_span");
            }
            if (managed_restore_ && input.sweep && basis_ && graph_) {
                if(input.stamp<=last_checked_stamp_) { processing_.reset(); return; }
                last_checked_stamp_=input.stamp;
                const auto anchor=map_from_logical();
                if (tracking_source_ != input.sweep->raw.source) {
                    tracking_source_ = input.sweep->raw.source;
                    tracking_ = {};
                    local_confirmation_ = {};
                }
                const auto body = canonical(pose3(input.raw));
                const auto step = tracking_.observe(*evidence_->preview_grid(), evidence_->resolution(),
                    {{anchor.x,anchor.y},anchor.yaw}, {body.x,body.y}, input.rays,
                    input.stamp,input.sweep->raw.circle);
                if (step.result == TrackingResult::lost) {
                    mode_ = "lost";
                    publish_observation("localization_lost", input.stamp, false, 0, 0, nullptr);
                }
                if (step.writable() || !step.anchor) local_confirmation_ = {};
                if (!step.writable()) {
                    if (step.anchor) publish_local_fit(input, {body.x,body.y}, *step.anchor);
                    processing_.reset();
                    return;
                }
                processing_->local_anchor = step.anchor;
            }
            if (sweep.terrain && !graph_ && std::none_of(input.rays.begin(),input.rays.end(),
                    [](const auto& ray){ return ray.kind==BeamKind::hit; })) {
                processing_.reset(); // no physical basis for an initial map anchor
                return;
            }
            const auto reservation=input.scan.size()+input.odom.size()+input.laser.size()+8192+36+SHA256_DIGEST_LENGTH;
            if (!sweep.terrain && reservation>legacy_limit) throw std::length_error("legacy record size");
            entry = &journal_.begin(reservation);
        } catch (const std::exception& error) {
            processing_.reset();
            RCLCPP_WARN(get_logger(), "Observation rejected before SDK: %s", error.what());
            return;
        }
        registered_.reset(); sdk_addscan_entered_ = false;
        sdk_raw_ = processing_->raw;
        fixed_status_ = 4;
        fixed_rejection_.clear();
        bool clean = false;
        std::string error_text;
        try {
            sdk_callback_seen_=true;++sdk_gate_calls_;AsynchronousSlamToolbox::laserCallback(scan);
            if (registered_) basis_ = registered_;
            interrupt_missing_circles();
            consume_scan(*scan, static_cast<std::uint64_t>(sampled));
            clean = fixed_status_ == 0 || legacy_ || !fixed_rejection_.empty();
            if (!clean) journal_.poison();
        } catch (const std::exception& error) {
            journal_.poison();
            error_text = error.what();
            RCLCPP_WARN(get_logger(), "Observation owner poisoned after SDK entry: %s", error.what());
        } catch (...) {
            journal_.poison(); error_text = "unknown exception after SDK entry";
        }
        try {
            last_continuation_ = continuation();
            const auto metadata = outcome_metadata(error_text);
            if (clean && !fixed_rejection_.empty()) {
                const auto proof = parse_json(metadata);
                if (!replayable_terminal(proof)) throw std::runtime_error("unverified fixed refusal");
                verify_rejection(proof);
                RCLCPP_WARN(get_logger(), "Observation %llu fixed evidence rejected: %s (registered=%d)",
                    static_cast<unsigned long long>(entry->sequence), fixed_rejection_.c_str(), int(bool(registered_)));
            }
            last_context_ = metadata;
            encode_observation(entry->payload, entry->sequence, metadata, processing_->scan, processing_->odom, processing_->laser,sweep.terrain?4:sweep?3:(bridge_?2:1));
            terminal_digest_=observation_digest(entry->payload);
            journal_.finish(clean);
            const auto event = !clean ? "journal_failed" :
                (fixed_rejection_.empty() ? "journal_processed" : "journal_rejected");
            if (graph_) publish_observation(event, processing_->stamp,
                registered_.has_value(), scan->ranges.size(), 0, nullptr);
        } catch (const std::exception& error) {
            journal_.poison();
            RCLCPP_ERROR(get_logger(), "Could not verify or encode observation outcome: %s", error.what());
            if (graph_) publish_observation("journal_failed", processing_->stamp,
                registered_.has_value(), scan->ranges.size(), 0, nullptr);
        }
        processing_.reset();
    }

    void interrupt_missing_circles() {
        if (!processing_->sweep || last_context_ == "{}" || !evidence_->cell_mode()) return;
        const auto previous = parse_json(last_context_);
        const auto& raw = processing_->sweep->raw;
        if (!previous.count("circle") || previous.get<std::string>("source") != raw.source
            || raw.circle != json_u64(previous,"circle") + 1)
            evidence_->interrupt_confirmation();
    }

    void consume_scan(const Scan& scan, std::uint64_t sampled) {
        if (legacy_ || !refresh_graph() || !basis_) {
            return;
        }
        const auto id = std::to_string(basis_->anchor_id);
        const rclcpp::Time stamp(scan.header.stamp, get_clock()->get_clock_type());
        if (stamp.nanoseconds() <= 0 || !graph_->anchors.count(id)) {
            return;
        }
        karto::Pose2 sample_odom;
        // Keep the original logical-pose preflight, but historical input never
        // queries a buffer whose listener is receiving newer physical TF.
        auto* helper = processing_replay_ ? historical_pose_.get() : pose_helper_.get();
        if (!helper || !helper->getOdomPose(sample_odom, scan.header.stamp)) {
            return;
        }
        GeometryScan frame{
            {{evidence_epoch_, reference_, 0, 0}, evidence_->evidence_revision() + 1,
             static_cast<std::uint64_t>(stamp.nanoseconds()), reference_, {}, {}},
            sampled, sampled, 0, evidence_epoch_, scan.header.frame_id, {}};
        std::size_t hits = 0;
        if (const auto& sweep = processing_->sweep) {
            frame.key.source.bridge_boot_id = sweep->raw.source;
            frame.key.raw_gid = sweep->raw.source;
            frame.key.bridge_gid = sweep->prediction_source;
            frame.key.sequence = sweep->raw.circle;
            frame.geometry_id = sweep->raw.frame_id;
            if (sweep.terrain) {
                frame.beams=circle_rays(sweep,processing_->laser_tf,false);
                frame.depth=depth::decode_frames(*sweep.terrain,stamp.nanoseconds(),[&](double x,double y) {
                    const auto pose=canonical(Pose{x,y,0});
                    return Point{pose.x,pose.y};
                });
            } else frame.beams = std::move(processing_->rays);
            for (const auto& beam : frame.beams) hits += beam.kind == BeamKind::hit;
        } else {
            auto laser = processing_->laser_tf.transform;
            if(bridge_) {
                tf2::Transform physical;tf2::fromMsg(laser,physical);
                laser=tf2::toMsg(rigid(bridge_->pose)*physical);
            }
            const tf2::Quaternion rotation(laser.rotation.x, laser.rotation.y, laser.rotation.z, laser.rotation.w);
            const Point origin{laser.translation.x, laser.translation.y};
            //Compatible Only old LaserScan observations interpret +inf as a clear.
            frame.beams.reserve(scan.ranges.size());
            for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
                const double range = scan.ranges[i];
                const bool hit = std::isfinite(range) && range >= scan.range_min && range < scan.range_max;
                const bool no_return = std::isinf(range) && range > 0.0;
                if (!hit && !no_return) {
                    frame.beams.push_back({i, BeamKind::invalid, origin, std::nullopt});
                    continue;
                }
                const double distance = hit ? range : no_return_clear_distance_m;
                const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
                const auto ray = tf2::quatRotate(rotation, tf2::Vector3(
                    distance * std::cos(angle), distance * std::sin(angle), 0.0));
                const auto kind = hit ? BeamKind::hit : BeamKind::clear;
                frame.beams.push_back({i, kind, origin, Point{origin.x + ray.x(), origin.y + ray.y()}});
                hits += hit;
            }
        }
        const StableBasis basis{graph_->sequence, id, basis_->raw_odom};
        auto& write = processing_->write;
        if (!processing_replay_ && evidence_->cell_mode()) {
            const auto prior = map_from_logical();
            write = MapWrite{graph_->sequence, basis_->anchor_id,
                map_write_delta({{prior.x, prior.y}, prior.yaw}, processing_->local_anchor,
                                registered_.has_value(), processing_->graph_before, graph_->sequence)};
        }
        frame.map_write_version = write ? write->version : 0;
        if (write) {
            if (write->graph != graph_->sequence || write->anchor != basis_->anchor_id)
                throw std::invalid_argument("map write differs from SDK graph");
            if (write->delta) apply_map_write(frame, *write->delta);
        } else {
            //Compatible Historical 5 cm owners and pre-versioned journal records.
            frame.association = GeometryAssociation::shape_only;
        }
        const auto before = evidence_->revision();
        const auto result = evidence_->consume(
            evidence_->revision(), basis, frame, &n10plus_geometry_profile, sampled, false);
        fixed_status_ = static_cast<int>(result.status);
        if (result.status == StableFrameStatus::capacity && result.rejection && evidence_->cell_mode()) {
            if (before != evidence_->revision()) throw std::logic_error("partial fixed commit");
            evidence_->interrupt_confirmation();
            fixed_rejection_ = result.rejection;
            return;
        }
        if (result.status == StableFrameStatus::applied) {
            if (!fixed_) {
                const auto& pixels = evidence_->raster().grid->pixels;
                fixed_ = std::any_of(pixels.begin(), pixels.end(), [](auto value) {
                    return value != static_cast<std::uint8_t>(OccupancyValue::unknown);
                });
            }
            publish_raster(stamp);
            // The SDK's registered pose always supersedes a local fit. Never
            // add a pre-SDK residual to a new graph.
            const auto local = !registered_ && graph_->sequence == processing_->graph_before
                ? processing_->local_anchor : std::nullopt;
            publish_observation("scan", stamp.nanoseconds(), registered_.has_value(),
                                frame.beams.size(), hits, &result, local);
        }
    }

    void publish_raster(const rclcpp::Time& stamp) {
        const auto& grid = *evidence_->preview_grid();
        if (published_version_ == grid.version && published_graph_ == graph_->sequence) {
            return;
        }
        if (evidence_->cell_mode()) {
            std_msgs::msg::UInt8MultiArray message;
            const auto layer=evidence_->depth_pixels();
            message.data = encode_cell_display(grid, .03, graph_->sequence,layer ? &*layer : nullptr);
            cell_pub_->publish(message);
            published_version_ = grid.version;
            published_graph_ = graph_->sequence;
            published_stamp_ns_ = stamp.nanoseconds();
            return;
        }
        nav_msgs::msg::OccupancyGrid message;
        message.header.stamp = stamp;
        message.header.frame_id = map_frame_;
        message.info.resolution = static_cast<float>(evidence_->resolution());
        message.info.width = static_cast<std::uint32_t>(grid.extent.upper.x - grid.extent.lower.x);
        message.info.height = static_cast<std::uint32_t>(grid.extent.upper.y - grid.extent.lower.y);
        message.info.origin.position.x = grid.origin.x;
        message.info.origin.position.y = grid.origin.y;
        message.info.origin.orientation.w = 1.0;
        message.data.reserve(grid.pixels.size());
        for (const auto pixel : grid.pixels) {
            message.data.push_back(pixel == static_cast<std::uint8_t>(OccupancyValue::unknown)
                ? -1 : static_cast<std::int8_t>(pixel));
        }
        raster_pub_->publish(message);
        published_version_ = grid.version;
        published_graph_ = graph_->sequence;
        published_stamp_ns_ = stamp.nanoseconds();
    }

    void publish_observation(const char* kind, std::int64_t stamp, bool registered,
                             std::size_t beams, std::size_t hits, const StableFrameResult* result,
                             std::optional<AnchorPose2D> local = std::nullopt) {
        std::ostringstream json;
        json.imbue(std::locale::classic());
        json.precision(17);
        json << '{';
        // Bind the physical map->odom transform to this exact graph cut.
        // A separate SDK pose topic cannot identify equal-time corrections.
        // A clear-only circle may update the grid, never the pose deadline.
        // Even a later graph correction must refer to a live hit-bearing scan.
        if ((result || local) && mode_ == "live") last_hit_stamp_ = hits ? stamp : 0;
        if (evidence_->cell_mode() && mode_ == "live" && basis_ && stamp > 0 &&
            stamp == last_hit_stamp_ && (result || local || std::string(kind) == "graph_correction")) {
            auto anchor = local ? pose3(*local) : map_from_logical();
            if (bridge_) anchor = compose(anchor, bridge_->pose);
            json << "\"map_from_odom\":[" << anchor.x << ',' << anchor.y << ',' << anchor.yaw << "],";
        }
        json << "\"attempt\":" << observation_text(attempt_) << ',';
        json << "\"kind\":\"" << kind << "\",\"stamp_ns\":" << stamp
             << ",\"reference_generation\":\"" << reference_ << "\",\"anchor_digest\":\"" << graph_->anchor_digest
             << "\",\"graph_sequence\":" << graph_->sequence << ",\"anchor_count\":" << graph_->anchors.size()
             << ",\"anchor_id\":" << (basis_ ? basis_->anchor_id : -1)
             << ",\"registered\":" << (registered ? "true" : "false")
             << ",\"fixed\":" << (fixed_ ? "true" : "false")
             << ",\"cell_owner\":" << (evidence_->cell_mode() ? "true" : "false")
             << ",\"display_revision\":" << evidence_->preview_grid()->version
             << ",\"beam_count\":" << beams << ",\"hit_count\":" << hits
             << ",\"evidence_revision\":" << evidence_->evidence_revision()
             << ",\"persistent_revision\":" << evidence_->persistent_revision()
             << ",\"raster_stamp_ns\":" << published_stamp_ns_
             << ",\"geometry\":\"" << (result && result->geometry == GeometryStatus::profile_missing
                                        ? "profile_missing" : "none") << "\"}";
        std_msgs::msg::String message;
        message.data = json.str();
        auto text = json.str();
        text.pop_back();
        std::ostringstream journal_fields;
        journal_fields << ",\"journal_owner_id\":" << observation_text(journal_.owner())
            << ",\"journal_assigned\":" << journal_.assigned()
            << ",\"journal_completed\":" << journal_.completed()
            << ",\"journal_acked\":" << journal_.acked()
            << ",\"journal_poisoned\":" << (journal_.poisoned() ? "true" : "false") << '}';
        message.data = text + journal_fields.str();
        observation_pub_->publish(message);
    }
};

}  // namespace
}  // namespace minimal_vehicle::native

int main(int argc, char** argv) {
    using namespace minimal_vehicle::native;
    rclcpp::init(argc, argv);
    OwnerGate gate;
    try {
        auto node = std::make_shared<StableSlam>(gate);
        node->start();
        OwnerExecutor executor(gate);
        executor.add_node(node);
        executor.spin();
        executor.remove_node(node);
    } catch (const std::exception& error) {
        RCLCPP_ERROR(rclcpp::get_logger("minimal_vehicle_humble"), "%s", error.what());
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
        return 1;
    }
    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    return 0;
}
