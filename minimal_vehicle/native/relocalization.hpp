#pragma once
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <vector>

namespace minimal_vehicle::relocalization {
class StableIndex;
struct Point { double x{}, y{}; };
struct Pose { double x{}, y{}, yaw{}; };
enum class Cell { Unknown, InferredFree, StableObstacle };
// Caller authenticates the map. Only StableObstacle contributes positive evidence.
struct Map {
    int width{}, height{};
    double resolution{}, origin_x{}, origin_y{};
    std::vector<Cell> cells;
};
// Hits are independently motion-compensated endpoints in the body frame at odom.
// IDs and timestamps must identify original sweeps, never repeated deliveries.
struct Frame { uint64_t id{}; double timestamp{}; Pose odom; std::vector<Point> hits; };
struct Seed { Pose pose; double radius{}, yaw_radius{}; };
struct Config {
    int yaw_bins{128};
    std::size_t max_nodes{500000}, max_points{4096}, max_map_cells{4000000};
    double min_score{0.85}, min_separation{0.15};
    std::size_t min_support{24};
    double distinct_distance{0.6}, distinct_yaw{0.3};
};
enum class Status { NoMatch, Ambiguous, Confirming, Confirmed, BudgetExceeded, Cancelled, InvalidInput };
struct Result {
    Status status{Status::NoMatch}; Pose candidate;
    double score{}, separation{}, residual{};
    std::size_t support{}, frames{}, nodes{};
};
// Single attempt, single thread. Construct a new instance on map/generation,
// seed, or odometry epoch change. No map writes, TF publication or SLAM access.
// Continuous pose intervals cover full translation/yaw domains. Resource/cancel
// exits NEVER confirm, even with a good incumbent.
class Matcher {
public:
    // trusted_prior is an automatic search ordering hint, never a domain limit
    // or score bonus. seed selects the separate manual local-only mode.
    Matcher(Map map, Config config = {}, std::optional<Seed> seed = {},
            std::optional<Pose> trusted_prior = {});
    Matcher(std::shared_ptr<const StableIndex>, Config config = {},
            std::optional<Seed> seed = {}, std::optional<Pose> trusted_prior = {});
    Result add(const Frame&, const std::function<bool()>& cancelled = {});
private:
    struct Fit { Pose pose; double score{}, residual{}; std::size_t support{}; };
    struct Region {
        Pose center; double dx{}, dy{}, da{}, bound{};
        std::vector<double> frame_bounds;
        std::optional<Pose> candidate;
        std::vector<Fit> frame_fits;
    };
    struct Sweep {
        std::vector<Point> hits;
        std::vector<double> lengths;
        std::vector<std::size_t> order;
        mutable std::map<double,std::vector<Point>> rotations;
    };
    struct Exploration {
        Status status{Status::NoMatch};
        Fit best;
        std::vector<Region> survivors;
        std::size_t nodes{};
        double discarded_upper{};
    };
    std::shared_ptr<const StableIndex> index_;
    const Map &map_; Config config_; std::optional<Seed> seed_;
    std::optional<Pose> trusted_prior_;
    std::vector<Frame> frames_;
    std::vector<Sweep> sweeps_;
    std::vector<Region> regions_;
    bool valid_{};
    uint64_t last_id_{}; double last_time_{}; bool seen_{};
    Result search(const Frame&, const std::function<bool()>&);
    double bound(Region&, double floor) const;
    bool supported(const Region&) const;
    Fit evaluate(Pose, const std::vector<Point>&) const;
    Fit refine(Pose, const std::vector<Point>&, std::size_t&, const std::function<bool()>&) const;
    std::vector<Region> roots() const;
    Exploration explore(const std::vector<Point>&, double max_range,
                        const std::function<bool()>&) const;
    void append_sweep(const Frame&);
    const std::vector<Point>& rotated(const Sweep&,double) const;
    Fit fit_region(Region&, const std::vector<Point>&, std::size_t&,
                   const std::function<bool()>&) const;
    Fit aggregate(const std::vector<Fit>&) const;
};
}
