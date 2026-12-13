#pragma once
#include "relocalization.hpp"
#include <memory>
#include <string>

namespace minimal_vehicle::relocalization {
// Immutable acceleration snapshot. Updating returns a new snapshot; readers of
// the old map never see new geometry. No disk or authoritative-map writes.
class StableIndex : public std::enable_shared_from_this<StableIndex> {
public:
    static std::shared_ptr<const StableIndex> build(Map, std::string identity);
    std::shared_ptr<const StableIndex> updated(const Map&, const std::string& identity) const;
    const Map& map() const { return map_; }
    unsigned char upper(int x0,int y0,int x1,int y1) const;
    std::optional<Point> nearest(Point,double radius) const;
    double truncated_distance(int x,int y) const;
private:
    struct Neighbors { int first{-1},second{-1}; };
    Map map_; std::string identity_;
    std::vector<int> integral_;
    std::vector<Neighbors> nearest_;
    std::vector<double> squared_lookup_;
    std::vector<unsigned char> score_lookup_;
    int reach_{};
    static constexpr double cutoff_=0.30;
    void initialize();
    void update_cell(int,int);
    void build_integral();
    Point center(int id) const;
};
}
