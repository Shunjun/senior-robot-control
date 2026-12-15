#include "free_evidence.hpp"

#include <algorithm>
#include <chrono>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string_view>

namespace {

using namespace minimal_vehicle::native;
using Clock = std::chrono::steady_clock;

void check(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void emit(char tag, FrameStatus status, const std::vector<Cell>& cells) {
    std::cout << tag << ' ' << static_cast<int>(status) << ' ' << cells.size();
    for (Cell cell : cells) {
        std::cout << ' ' << cell.x << ' ' << cell.y;
    }
    std::cout << '\n';
}

void check_rejected_frames() {
    FreeEvidence evidence;
    FreeFrame frame{0, 0, {{"backend", "bridge", 1, 1}, "r", "digest", "a"},
                    {{{.025, .025}, {.075, .025}}}};
    const auto unknown = [](const AnchorScope&, Cell) { return 0.0; };
    auto attempt = evidence.update(frame, unknown);
    check(attempt.status == FrameStatus::applied && attempt.qualified.empty(), "frame 0");
    frame.ros_stamp_ns = 1;
    frame.sample_steady_ns = 500'000'000;
    frame.hits.push_back({{.025, .125}, {std::numeric_limits<double>::infinity(), .05}});
    attempt = evidence.update(frame, unknown);
    check(attempt.status == FrameStatus::invalid_ray && attempt.qualified.empty(),
          "nonfinite hit produced evidence");
    frame.hits.pop_back();
    frame.hits.push_back({{.025, .025}, {.125, .025}});
    bool threw = false;
    try {
        evidence.update(frame, [](const AnchorScope&, Cell) -> double {
            throw std::runtime_error("prior unavailable");
        });
    } catch (const std::runtime_error&) {
        threw = true;
    }
    check(threw, "expected prior lookup failure");
    frame.hits.pop_back();
    attempt = evidence.update(frame, unknown);
    check(attempt.status == FrameStatus::applied && attempt.qualified.empty(), "retry frame 1");
    frame.ros_stamp_ns = 2;
    frame.sample_steady_ns = 1'000'000'000;
    attempt = evidence.update(frame, unknown);
    check(attempt.status == FrameStatus::applied && attempt.qualified == std::vector<Cell>{{0, 0}},
          "failed frames changed confidence");
}

void check_large_windows() {
    constexpr std::size_t budget = 32u << 20;
    for (const bool split : {false, true}) {
        FreeEvidence evidence(.03, FreeEvidence::Mode::cells);
        const auto prior = [](const AnchorScope&, Cell) { return 0.0; };
        FreeFrame frame{1, 1, {{"source","bridge",1,1},"r","digest","0"}, {}};
        for (int row = 0; row < 101; ++row) {
            const double y = (row + .5) * .03;
            frame.clears.push_back({{.015, y}, {30.015, y}});
            if (split && row == 49) {
                check(evidence.update(frame, prior).status == FrameStatus::applied, "first half");
                ++frame.ros_stamp_ns;
                ++frame.sample_steady_ns;
                frame.clears.clear();
            }
        }
        check(evidence.update(frame, prior).status == FrameStatus::applied, "large window");
        const auto bytes = evidence.encode_runtime(budget);
        auto restored = FreeEvidence::restore_runtime(bytes, budget);
        check(restored.encode_runtime(budget) == bytes, "large confidence restore");
        for (int i = 0; i < 2; ++i) {
            ++frame.ros_stamp_ns;
            ++frame.sample_steady_ns;
            const auto result = restored.update(frame, prior);
            check(result.status == FrameStatus::applied, "large window continuation");
            if (i) check(result.inferred_cells.size() == 1001 * frame.clears.size(), "lost free cells");
        }
    }
}

void check_runtime_snapshot() {
    FreeEvidence original(.03, FreeEvidence::Mode::cells);
    const auto prior=[](const AnchorScope&,Cell){ return 0.0; };
    FreeFrame frame{100,1'000'000'000,{{"source","bridge",1,1},"r","digest","0"},
        {{{.015,.015},{.315,.015}}}};
    const auto first = original.update(frame,prior);
    check(first.status==FrameStatus::applied && first.measured.empty() &&
          first.hit_pages.size()==1 && first.hit_pages.front().ray==0,
          "current measured ray waited for ordinary free qualification");
    frame.ros_stamp_ns=200;frame.sample_steady_ns=1'400'000'000;
    check(original.update(frame,prior).status==FrameStatus::applied,"runtime partial free");
    const auto frozen=original;
    const auto bytes=frozen.encode_runtime(65536);
    auto restored=FreeEvidence::restore_runtime(bytes,65536);
    frame.ros_stamp_ns=300;frame.sample_steady_ns=2'000'000'000;
    const auto a=original.update(frame,prior),b=restored.update(frame,prior);
    auto left=a.measured,right=b.measured;
    const auto less=[](Cell x,Cell y){ return x.x<y.x || (x.x==y.x && x.y<y.y); };
    std::sort(left.begin(),left.end(),less);std::sort(right.begin(),right.end(),less);
    check(!left.empty() && left==right,"partial free snapshot lost first stamp/count/belief");
    check(frozen.encode_runtime(65536)==bytes,"frozen free copy was mutated by live updates");
    bool rejected=false;
    try { (void)frozen.encode_runtime(32); } catch(const std::length_error&) { rejected=true; }
    check(rejected,"runtime budget silently truncated");
    auto damaged=bytes;damaged.back()^=1;rejected=false;
    try { (void)FreeEvidence::restore_runtime(damaged,65536); } catch(const std::exception&) {rejected=true;}
    check(rejected,"bad runtime checksum accepted");
    damaged=bytes;damaged.push_back(0);rejected=false;
    try { (void)FreeEvidence::restore_runtime(damaged,65536); } catch(const std::exception&) {rejected=true;}
    check(rejected,"runtime trailing bytes accepted");
    FreeEvidence clear(.03,FreeEvidence::Mode::cells);
    FreeFrame no_return{1,100'000'000,frame.scope,{},{{{.015,.015},{5.015,.015}}},"geometry"};
    clear.update(no_return,prior);++no_return.ros_stamp_ns;no_return.sample_steady_ns+=100'000'000;
    clear.update(no_return,prior);
    auto clear_restored=FreeEvidence::restore_runtime(clear.encode_runtime(65536),65536);
    ++no_return.ros_stamp_ns;no_return.sample_steady_ns+=100'000'000;
    const auto live_clear=clear.update(no_return,prior),restored_clear=clear_restored.update(no_return,prior);
    check(!live_clear.inferred_cells.empty() && live_clear.inferred_cells.size()==restored_clear.inferred_cells.size()
        && clear.encode_runtime(65536)==clear_restored.encode_runtime(65536),"partial no-return run lost on restore");

}

void check_exact_corner_hit() {
    FreeEvidence evidence;
    FreeFrame frame{0, 0, {{"backend", "bridge", 1, 1}, "r", "digest", "a"},
                    {{{.025, .125}, {.1, .05}}}};
    const auto unknown = [](const AnchorScope&, Cell) { return 0.0; };
    for (unsigned i = 0; i < 3; ++i) {
        frame.ros_stamp_ns = i;
        frame.sample_steady_ns = i * 500'000'000;
        const auto result = evidence.update(frame, unknown);
        check(result.status == FrameStatus::applied, "corner hit rejected");
        auto qualified = result.qualified;
        std::sort(qualified.begin(), qualified.end(), [](Cell left, Cell right) {
            return left.x < right.x || (left.x == right.x && left.y < right.y);
        });
        check(i < 2 ? qualified.empty() : qualified == std::vector<Cell>{{0, 1}, {0, 2}, {1, 1}},
              "corner ray emitted cells at or beyond its hit");
    }
}

void check_no_return_needs_consecutive_frames() {
    FreeEvidence evidence;
    const Cell measured_obstacle{0, 0};
    const Cell occupied_without_prior_clears{80, 0};
    const RaySegment clear{{.025, .025}, {5.025, .025}};
    FreeFrame frame{0, 0, {{"backend", "bridge", 1, 1}, "r", "digest", "a"},
                    {{{.025, .025}, {2.025, .025}}}};
    const auto prior = [&](const AnchorScope&, Cell cell) {
        return cell == measured_obstacle || cell == occupied_without_prior_clears ? 5.0 : 0.0;
    };
    const auto update = [&](bool expected) {
        ++frame.ros_stamp_ns;
        frame.sample_steady_ns += 100'000'000;
        const auto result = evidence.update(frame, prior);
        check(result.status == FrameStatus::applied, "scan rejected");
        for (const auto cell : {measured_obstacle, occupied_without_prior_clears}) {
            const bool cleared = std::find(result.qualified.begin(), result.qualified.end(), cell)
                != result.qualified.end();
            check(cleared == expected, expected ? "third consecutive no-return did not clear"
                                                 : "obstacle cleared without three consecutive no-returns");
        }
    };
    for (int i = 0; i < 5; ++i) {
        update(false);
    }
    frame.hits.clear();
    frame.clears = {clear};
    update(false);
    update(false);

    frame.clears.clear();
    update(false);
    frame.clears = {clear};
    update(false);
    update(false);
    update(true);
}

void check_inferred_source_qualification() {
    FreeEvidence evidence;
    FreeFrame frame{0, 0, {{"backend", "bridge", 1, 1}, "r", "digest", "a"}, {},
                    {{{.025, .025}, {5.025, .025}}}};
    const auto unknown = [](const AnchorScope&, Cell) { return 0.0; };
    const auto update = [&] {
        ++frame.ros_stamp_ns;
        frame.sample_steady_ns += 100'000'000;
        return evidence.update(frame, unknown);
    };
    check(update().inferred.empty() && update().inferred.empty(), "inferred source qualified early");
    auto third = update();
    check(third.inferred.size() == 1 && third.measured.empty(), "third no-return was not separately classified");
    frame.hits = {{{.025, .025}, {2.025, .025}}};
    frame.clears.clear();
    check(update().inferred.empty(), "hit produced inference");
    frame.hits.clear();
    frame.clears = {{{.025, .025}, {5.025, .025}}};
    check(update().inferred.empty() && update().inferred.empty(), "hit failed to reset ray qualification");
    check(update().inferred.size() == 1, "new three-frame inference failed");
    frame.geometry_id = "another-sensor-geometry";
    check(update().inferred.empty(), "unrelated geometry inherited source qualification");
}

void replay(std::istream& input, bool profile) {
    char tag;
    std::size_t count;
    check(static_cast<bool>(input >> tag >> count) && tag == 'P', "missing priors");
    std::vector<std::pair<Cell, double>> priors;
    for (std::size_t i = 0; i < count; ++i) {
        Cell cell;
        double value;
        check(static_cast<bool>(input >> cell.x >> cell.y >> value), "bad prior");
        priors.emplace_back(cell, value);
    }
    const FreeEvidence::InitialBelief initial_belief = [&](const AnchorScope&, Cell cell) {
        const auto prior = std::find_if(priors.begin(), priors.end(), [&](const auto& entry) {
            return entry.first == cell;
        });
        return prior == priors.end() ? 0.0 : prior->second;
    };
    FreeEvidence evidence;
    std::vector<std::int64_t> durations;
    while (input >> tag) {
        if (tag == 'D') {
            double size;
            RaySegment ray;
            check(static_cast<bool>(input >> size >> ray.origin.x >> ray.origin.y
                                           >> ray.endpoint.x >> ray.endpoint.y), "bad segment");
            std::vector<Cell> cells;
            const auto status = detail::segment_cells(ray, size, cells);
            emit(tag, status, cells);
            continue;
        }
        check(tag == 'F', "bad trace tag");
        FreeFrame frame;
        auto& scope = frame.scope;
        auto& source = scope.source;
        check(static_cast<bool>(
            input >> frame.ros_stamp_ns >> frame.sample_steady_ns
                  >> source.backend_boot >> source.bridge_boot_id
                  >> source.capture_generation >> source.clock_generation
                  >> scope.reference_generation >> scope.anchor_digest >> scope.anchor_id
                  >> count), "bad frame");
        frame.hits.reserve(count);
        for (std::size_t i = 0; i < count; ++i) {
            std::string kind;
            RaySegment ray;
            check(static_cast<bool>(input >> kind >> ray.origin.x >> ray.origin.y
                                           >> ray.endpoint.x >> ray.endpoint.y), "bad beam");
            if (kind == "hit") {
                frame.hits.push_back(ray);
            } else {
                check(kind == "no_return" || kind == "self" || kind == "invalid" || kind == "clear",
                      "unknown beam kind");
            }
        }
        const auto start = Clock::now();
        auto result = evidence.update(frame, initial_belief);
        if (profile) {
            const auto elapsed = Clock::now() - start;
            durations.push_back(std::chrono::duration_cast<std::chrono::nanoseconds>(elapsed).count());
        }
        auto& cells = result.qualified;
        std::sort(cells.begin(), cells.end(), [](Cell left, Cell right) {
            return left.x < right.x || (left.x == right.x && left.y < right.y);
        });
        emit(tag, result.status, cells);
    }
    check(input.eof(), "could not read trace");
    if (!durations.empty()) {
        std::sort(durations.begin(), durations.end());
        const auto count = durations.size();
        std::cerr << "core frames=" << count << " p50_ns=" << durations[(count - 1) / 2]
                  << " p95_ns=" << durations[(95 * count + 99) / 100 - 1]
                  << " max_ns=" << durations.back() << '\n';
    }
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const bool profile = argc == 3 && std::string_view{argv[2]} == "--profile";
        check(argc == 2 || profile, "usage: free_evidence_test TRACE [--profile]");
        std::ifstream input(argv[1]);
        check(static_cast<bool>(input), "could not open trace");
        std::ios::sync_with_stdio(false);
        if (!profile) {
            check_large_windows();
            check_runtime_snapshot();
            check_rejected_frames();
            check_exact_corner_hit();
            check_no_return_needs_consecutive_frames();
            check_inferred_source_qualification();
        }
        replay(input, profile);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
