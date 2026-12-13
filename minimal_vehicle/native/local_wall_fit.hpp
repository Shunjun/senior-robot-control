#pragma once
#include "fixed_raster.hpp"
#include <algorithm>
#include <cmath>
#include <optional>

namespace minimal_vehicle::native {

// One point-to-line step in map axes about the predicted body centre.
// No odometry update, candidate search or dependence on the previous fit.
class LocalWallFit {
    struct Pair { Point offset, normal; double residual; };
    std::vector<Pair> pairs_;

public:
    void add(const FixedGrid& grid, double resolution, Point hit, Point centre) {
        const auto w = grid.extent.upper.x - grid.extent.lower.x;
        const auto h = grid.extent.upper.y - grid.extent.lower.y;
        const double u = (hit.x - grid.origin.x) / resolution, v = (hit.y - grid.origin.y) / resolution;
        if (!(u >= 0 && v >= 0 && u < w && v < h)) return;
        // 5 degrees at 4 m; cap work even on unusually fine maps.
        const int radius = std::min(14, static_cast<int>(std::ceil(.36 / resolution)));
        const auto x = static_cast<std::int64_t>(u), y = static_cast<std::int64_t>(v);
        const auto wall = [&](auto i, auto j) {
            return i >= 0 && i < w && j >= 0 && j < h && grid.pixels[j * w + i] == 4;
        };
        auto a = x, b = y;
        double best = .36 * .36 / (resolution * resolution);
        bool found = false;
        for (auto j = y - radius; j <= y + radius; ++j)
            for (auto i = x - radius; i <= x + radius; ++i) {
                if (!wall(i, j)) continue;
                const double dx = i + .5 - u, dy = j + .5 - v, d = dx * dx + dy * dy;
                if (d < best) { found = true; best = d; a = i; b = j; }
            }
        if (!found) return;

        // Fit the tangent of a short stable segment, ignoring ends with
        // insufficient support and corners with two competing directions.
        double xx = 0, xy = 0, yy = 0, sx = 0, sy = 0, n = 0;
        for (int j = -3; j <= 3; ++j)
            for (int i = -3; i <= 3; ++i) {
                if (!wall(a + i, b + j)) continue;
                sx += i; sy += j; xx += i * i; xy += i * j; yy += j * j; ++n;
            }
        if (n < 5) return;
        xx -= sx * sx / n; xy -= sx * sy / n; yy -= sy * sy / n;
        if (std::hypot(xx - yy, 2 * xy) < .8 * (xx + yy)) return;
        const double angle = .5 * std::atan2(2 * xy, xx - yy);
        const Point normal{-std::sin(angle), std::cos(angle)};
        const double dx = a + .5 + sx / n - u, dy = b + .5 + sy / n - v;
        if (std::abs(dx * normal.y - dy * normal.x) > 2) return;
        // Reject competing surfaces within one cell of the best distance.
        // Neighbours along the same tangent are not competing surfaces.
        const double limit = std::sqrt(best) + 1;
        const auto range = static_cast<int>(std::ceil(limit));
        for (auto j = y - range; j <= y + range; ++j)
            for (auto i = x - range; i <= x + range; ++i) {
                if (!wall(i, j)) continue;
                if (std::abs((i - a) * normal.x + (j - b) * normal.y) < 2) continue;
                const double ex = i + .5 - u, ey = j + .5 - v;
                if (ex * ex + ey * ey <= limit * limit) return;
            }
        pairs_.push_back({{hit.x - centre.x, hit.y - centre.y}, normal,
                          resolution * (dx * normal.x + dy * normal.y)});
    }

    struct Correction {
        AnchorPose2D anchor;
        bool crosses_cells;
    };

    std::optional<Correction> solve(AnchorPose2D prediction, Point body, Point centre,
                                    double resolution, unsigned samples) const {
        if (pairs_.size() < 24 || pairs_.size() * 3 < samples * 2) return std::nullopt;
        // Eliminate translation from the normal equations. Require both
        // independent wall normals and a yaw lever arm after elimination.
        double xx = 0, xy = 0, yy = 0, xt = 0, yt = 0, tt = 0, xr = 0, yr = 0, tr = 0, before = 0;
        for (auto [p, n, r] : pairs_) {
            const double t = p.x * n.y - p.y * n.x;
            xx += n.x * n.x; xy += n.x * n.y; yy += n.y * n.y;
            xt += n.x * t; yt += n.y * t; tt += t * t;
            xr += n.x * r; yr += n.y * r; tr += t * r; before += r * r;
        }
        const double count = pairs_.size(), det = xx * yy - xy * xy;
        // Ignore sub-half-cell noise and require a second normal with roughly 10% support.
        if (det < .08 * count * count || before < count * .25 * resolution * resolution) return std::nullopt;
        const double ax = (yy * xt - xy * yt) / det, ay = (xx * yt - xy * xt) / det;
        const double spread = tt - xt * ax - yt * ay;
        if (spread < count * .09) return std::nullopt;
        const double yaw = (tr - ax * xr - ay * yr) / spread;
        const double dx = (yy * xr - xy * yr) / det - ax * yaw, dy = (xx * yr - xy * xr) / det - ay * yaw;
        if (std::abs(yaw) > .0873 || std::hypot(dx, dy) > .15) return std::nullopt;
        const double c = std::cos(yaw), s = std::sin(yaw);
        double after = 0;
        std::size_t shifted = 0;
        for (auto [p, n, r] : pairs_) {
            const double normal_shift = n.x * (dx + (c - 1) * p.x - s * p.y)
                                      + n.y * (dy + s * p.x + (c - 1) * p.y);
            if (std::abs(normal_shift) >= resolution) ++shifted;
            const double e = r - normal_shift;
            after += e * e;
        }
        // RMS must at least halve and finish within one grid cell.
        if (after > .25 * before || after > count * resolution * resolution) return std::nullopt;
        const double angle = prediction.yaw + yaw;
        const AnchorPose2D anchor{
            {centre.x + dx - std::cos(angle) * body.x + std::sin(angle) * body.y,
             centre.y + dy - std::sin(angle) * body.x - std::cos(angle) * body.y}, angle};
        // A small turn can move a distant wall by a full cell. Require a
        // supported segment (10% of the fit), not an isolated long return.
        return Correction{anchor, std::hypot(dx, dy) >= resolution || shifted * 10 >= pairs_.size()};
    }
};
}  // namespace minimal_vehicle::native
