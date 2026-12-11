#include "n10plus_geometry_profile.hpp"
#include "stable_evidence.hpp"
#include "cell_evidence.hpp"

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/any_executable.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "slam_toolbox/slam_toolbox_async.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/exceptions.h"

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
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace minimal_vehicle::native {
namespace {

constexpr double no_return_clear_distance_m = 5.0;

using Scan = sensor_msgs::msg::LaserScan;
using Anchors = std::map<std::string, AnchorPose2D>;
using OwnerGate = std::recursive_mutex;
using Steady = std::chrono::steady_clock;
using Bytes = std::vector<std::uint8_t>;
using Digest = std::array<unsigned char, SHA256_DIGEST_LENGTH>;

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
    }

private:
    OwnerGate& gate_;
    const std::string boot_ = new_identity();
    std::string reference_ = new_identity();
    std::unique_ptr<MappingEvidence> evidence_ = std::make_unique<MappingEvidence>();
    std::optional<StableGraphCut> graph_;
    std::optional<BasisPin> basis_;
    std::optional<BasisPin> registered_;
    bool legacy_ = false;
    bool fixed_ = true;  // Fresh/cleared maps have a v3 cut even before the first confirmed obstacle.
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
        if (!fixed_) {
            return AsynchronousSlamToolbox::serializePoseGraphCallback(header, request, response);
        }
        try {
            std::filesystem::remove(request->filename + ".fixed-proof");
            if (!refresh_graph()) {
                throw std::runtime_error("fixed save requires its SDK graph");
            }
            const auto captured = evidence_->capture_checkpoint();
            const auto pixels = evidence_->persistent_pixels();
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
            write_fixed(request->filename, encode_checkpoint(captured), pixels);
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
                    auto candidate = MappingEvidence::restore_checkpoint(decode_checkpoint(payload), *graph_);
                    write_fixed(prefix, payload, candidate->persistent_pixels());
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
        const auto raw = anchor_pose(odom);
        auto* committed = AsynchronousSlamToolbox::addScan(laser, scan, odom);
        if (committed) {
            boost::mutex::scoped_lock lock(smapper_mutex_);
            registered_ = BasisPin{committed->GetUniqueId(), raw};
        }
        return committed;
    }

    void laserCallback(Scan::ConstSharedPtr scan) override {
        std::lock_guard<OwnerGate> lock(gate_);
        const auto sampled = std::chrono::duration_cast<std::chrono::nanoseconds>(
            Steady::now().time_since_epoch()).count();
        registered_.reset();
        AsynchronousSlamToolbox::laserCallback(scan);
        if (registered_) {
            basis_ = registered_;
        }
        try {
            consume_scan(*scan, static_cast<std::uint64_t>(sampled));
        } catch (const tf2::TransformException& error) {
            RCLCPP_DEBUG(get_logger(), "Stable scan requires exact odom TF: %s", error.what());
        } catch (const std::exception& error) {
            RCLCPP_WARN(get_logger(), "Stable scan: %s", error.what());
        }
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
        if (!pose_helper_->getOdomPose(sample_odom, scan.header.stamp)) {
            return;
        }
        const auto laser = tf_->lookupTransform(odom_frame_, scan.header.frame_id, stamp).transform;
        const tf2::Quaternion rotation(laser.rotation.x, laser.rotation.y, laser.rotation.z, laser.rotation.w);
        const Point origin{laser.translation.x, laser.translation.y};
        GeometryScan frame{
            {{boot_, reference_, 0, 0}, evidence_->evidence_revision() + 1,
             static_cast<std::uint64_t>(stamp.nanoseconds()), reference_, {}, {}},
            sampled, sampled, 0, boot_, scan.header.frame_id, {}};
        frame.beams.reserve(scan.ranges.size());
        std::size_t hits = 0;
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
        const StableBasis basis{graph_->sequence, id, basis_->raw_odom};
        const auto result = evidence_->consume(
            evidence_->revision(), basis, frame, &n10plus_geometry_profile, sampled, false);
        if (result.status == StableFrameStatus::applied) {
            if (!fixed_) {
                const auto& pixels = evidence_->raster().grid->pixels;
                fixed_ = std::any_of(pixels.begin(), pixels.end(), [](auto value) {
                    return value != static_cast<std::uint8_t>(OccupancyValue::unknown);
                });
            }
            publish_raster(stamp);
            publish_observation("scan", stamp.nanoseconds(), registered_.has_value(),
                                frame.beams.size(), hits, &result);
        }
    }

    void publish_raster(const rclcpp::Time& stamp) {
        const auto& grid = *evidence_->preview_grid();
        if (published_version_ == grid.version && published_graph_ == graph_->sequence) {
            return;
        }
        if (evidence_->cell_mode()) {
            std_msgs::msg::UInt8MultiArray message;
            message.data = encode_cell_display(grid, .03, graph_->sequence);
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
                             std::size_t beams, std::size_t hits, const StableFrameResult* result) {
        std::ostringstream json;
        json.imbue(std::locale::classic());
        json << "{\"kind\":\"" << kind << "\",\"stamp_ns\":" << stamp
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
