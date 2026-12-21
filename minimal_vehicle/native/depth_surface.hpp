#pragma once
#include <cstdint>
#include <deque>
#include <optional>
#include <vector>
#include <utility>
#include <limits>

namespace minimal_vehicle::depth {
using Time = std::int64_t;
constexpr double cell = .03;
constexpr double step_height = .03;
constexpr Time history_ns = 1000000000; // telemetry ingress and EKF trajectory horizon
constexpr Time live_age_ns = 1000000000; // existing live expiry, never applied to reference()
struct Pose { double x=0,y=0,z=0,roll=0,pitch=0,yaw=0; };
struct Point { double x,y,z; };
Point transform(Point,Pose);
struct Camera { double fx,fy,cx,cy; };
class Projector {
    Camera camera_;
    Point origin_,right_,down_,forward_;
public:
    Projector(Camera, Pose mount, Pose body);
    Point pixel(Point) const; // rectified u, v and optical depth
    Point operator()(double u,double v,double metres) const;
};

// Built only for calibrated headroom checks, from this frame's valid returns.
class RayImage {
    Projector project_;
    std::uint32_t width_,height_;
    std::vector<double> depth_;
    bool inside(Point) const;
    std::size_t pixel(Point) const;
public:
    RayImage(Projector,std::uint32_t width,std::uint32_t height,const std::vector<Point>&);
    bool clears(Point ground,double height) const;
};

class History {
    struct Entry { Time t; std::optional<Pose> pose; };
    std::deque<Entry> samples_;
public:
    void clear() { samples_.clear(); }
    void add(Time,std::optional<Pose>);
    std::optional<Pose> at(Time) const;
};

struct Observation {
    Time stamp=0;
    double x=0,y=0,z=0,dx=0,dy=0,error=0;
    double origin_z=0; // body origin in this observation's datum
    bool fitted=false, edge=false;
    Time datum=0; // first capture in this connected patch, zero if unresolved
    std::uint64_t generation=0;
    double height(double u,double v) const { return z+dx*(u-x)+dy*(v-y); }
};

enum class Clearance { unknown, insufficient, sufficient };
struct Surface : Observation {
    Clearance clearance_state=Clearance::unknown;
    double clearance=std::numeric_limits<double>::quiet_NaN();
    double ray_clearance=0; // lower bound, not an underside return
    bool risk=false, occluded=false;
};

struct Frame {
    Time stamp=0, datum=0;
    double body_x=0, body_y=0, origin_z=0;
    std::optional<double> required_clearance;
    // Motion between independently aligned captures in the same datum.
    Point travel{};
    double alignment_error=0,travel_error=0;
};

// delta() contains geometry candidates only. Stability requires independent evidence.
// Compare both generation and datum before combining samples. Heights share a local datum only.
class Window {
public:
    static constexpr int radius=167, width=2*radius+1;
    const std::vector<int>& touched() const { return touched_; }
    const Surface& surface(int index) const { return slots_.at(index).latest; }
    Window();
    void reset();
    bool update(Time,double x,double y,const std::vector<Point>&,
                std::optional<double> required_clearance=std::nullopt,const RayImage* rays=nullptr);
    std::optional<Frame> frame_at(Time) const;
    std::optional<Surface> at(Time,double x,double y) const;
    // Historical geometry only. No instantaneous risk or clearance information.
    std::optional<Observation> reference(Time,double x,double y) const;
    const std::vector<Observation>& delta() const { return delta_; }
    std::uint64_t generation() const { return generation_; }
    double offset() const { return offset_; }
    Time last_stamp() const { return last_; }
private:
    struct Slot {
        Surface latest,previous;
        Time frame=0;
        Point low{};
        Observation support;
        double body_x=0,body_y=0;
    };
    std::vector<int> touched_;
    int cx_=0,cy_=0;
    Frame frame_,previous_frame_;
    Time last_=0;
    std::uint64_t generation_=0;
    double offset_=0;
    std::vector<Slot> slots_;
    std::vector<Observation> delta_;
    static int index(int x,int y);
    void roll(int x,int y);
    void fit(Surface&) const;
    const Slot* find(double x,double y) const;
    struct Alignment { Time datum; double offset,error; };
    Alignment align(Time,double x,double y,const std::vector<int>&,
                    std::vector<std::pair<double,double>>&) const;
};
}
