#pragma once
#include "local_surface.hpp"

namespace minimal_vehicle::native {

// Match in map axes about the predicted body. All iterations evaluate one
// absolute correction to that prediction against the same correspondences.
class LocalWallFit {
    struct Pair {
        Point offset;
        LocalSurfaceView::Match match;
        double variance, share;
    };
    struct Delta { double x = 0, y = 0, yaw = 0; };
    struct Equations {
        double xx = 0, xy = 0, yy = 0, xt = 0, yt = 0, tt = 0;
        double xr = 0, yr = 0, tr = 0, noise = 0;
        double cost = 0, prior_squared = 0, squared = 0, weight = 0, shifted = 0;

        // Rotate translations into the two principal normal directions.
        // Eliminate only supported translations before testing yaw spread.
        Delta solve(double lever, LocalFitMetrics& metrics) const {
            const double gap = std::hypot(xx - yy, 2 * xy);
            const double angle = .5 * std::atan2(2 * xy, xx - yy);
            const double c = std::cos(angle), s = std::sin(angle);
            const double major = (xx + yy + gap) * .5, minor = (xx + yy - gap) * .5;
            const double a = major > noise ? 1 / major : 0;
            const double b = minor > noise ? 1 / minor : 0;
            const double rx = c * xr + s * yr, ry = c * yr - s * xr;
            const double tx = c * xt + s * yt, ty = c * yt - s * xt;
            const double spread = tt - a * tx * tx - b * ty * ty;
            const double turn = spread > noise ? (tr - a * tx * rx - b * ty * ry) / spread : 0;
            metrics.rank = (a > 0) + (b > 0) + (spread > noise);
            const double u = a * (rx - tx * turn), v = b * (ry - ty * turn);
            return {c * u - s * v, s * u + c * v, turn / lever};
        }
    };

    std::vector<Pair> pairs_;
    std::unordered_map<std::size_t, std::size_t> density_;
    double resolution_;
    LocalFitMetrics& metrics_;

    Equations linearize(Delta pose, double lever) const {
        Equations eq;
        const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
        for (const auto& pair : pairs_) {
            const auto p = pair.offset, n = pair.match.normal;
            const Point q{c * p.x - s * p.y, s * p.x + c * p.y};
            const double shift = n.x * (pose.x + q.x - p.x) + n.y * (pose.y + q.y - p.y);
            const double error = pair.match.residual - shift;
            // Cauchy loss with beam, quantization and fitted surface uncertainty.
            const double w = pair.share / (pair.variance + error * error);
            const double t = (q.x * n.y - q.y * n.x) / lever;
            const double r = error + n.x * pose.x + n.y * pose.y + t * lever * pose.yaw;
            eq.xx += w * n.x * n.x; eq.xy += w * n.x * n.y; eq.yy += w * n.y * n.y;
            eq.xt += w * n.x * t; eq.yt += w * n.y * t; eq.tt += w * t * t;
            eq.xr += w * n.x * r; eq.yr += w * n.y * r; eq.tr += w * t * r;
            eq.noise += w * pair.match.angular_variance;
            eq.cost += pair.share * std::log1p(error * error / pair.variance);
            eq.prior_squared += w * pair.match.residual * pair.match.residual;
            eq.squared += w * error * error;
            eq.weight += w;
            if (std::abs(shift) >= resolution_) eq.shifted += w;
        }
        return eq;
    }

public:
    LocalWallFit(double resolution, LocalFitMetrics& metrics) : resolution_(resolution), metrics_(metrics) {}

    void add(Point hit, Point centre, LocalSurfaceView::Match match, double error) {
        ++density_[match.support];
        const double variance = resolution_ * resolution_ / 12 + error * error + match.surface_variance_m2;
        pairs_.push_back({{hit.x - centre.x, hit.y - centre.y}, match, variance, 0});
        ++metrics_.pairs;
    }

    struct Correction {
        AnchorPose2D anchor;
        bool crosses_cells;
    };

    std::optional<Correction> solve(AnchorPose2D prediction, Point body, Point centre) {
        // Three distinct supports are needed to corroborate a two-parameter
        // single-wall fit. Repeated beams at one pixel get one vote in total.
        if (density_.size() < 3) return std::nullopt;
        double range_sq = 0;
        for (auto& pair : pairs_) {
            pair.share = 1. / density_.at(pair.match.support);
            const auto p = pair.offset;
            range_sq += pair.share * (p.x * p.x + p.y * p.y);
        }
        const double lever = std::max(resolution_, std::sqrt(range_sq / density_.size()));
        Delta best;
        auto eq = linearize(best, lever);
        // Precision of the mean of independent quantized supports. The
        // cost floor is one such displacement on one noise-free beam.
        const double precision = resolution_ / std::sqrt(12. * density_.size());
        const double cost_floor = std::log1p(1. / density_.size());
        for (;;) {
            ++metrics_.iterations;
            const auto next = eq.solve(lever, metrics_);
            if (std::abs(next.yaw) > .0873 || std::hypot(next.x, next.y) > .15) break;
            const auto trial = linearize(next, lever);
            if (!(trial.cost < eq.cost)) break;
            const double change = std::hypot(next.x - best.x, next.y - best.y)
                                + lever * std::abs(next.yaw - best.yaw);
            const double gain = eq.cost - trial.cost;
            best = next;
            eq = trial;
            if (change <= precision || gain <= cost_floor) break;
        }
        // Compare both poses on identical supports and identical final weights.
        if (eq.prior_squared < eq.weight * .25 * resolution_ * resolution_ ||
            eq.squared > .25 * eq.prior_squared || eq.squared > eq.weight * resolution_ * resolution_)
            return std::nullopt;
        const double angle = prediction.yaw + best.yaw;
        const AnchorPose2D anchor{
            {centre.x + best.x - std::cos(angle) * body.x + std::sin(angle) * body.y,
             centre.y + best.y - std::sin(angle) * body.x - std::cos(angle) * body.y}, angle};
        // A small turn can move a distant supported segment by a cell.
        return Correction{anchor, std::hypot(best.x, best.y) >= resolution_ || eq.shifted * 10 >= eq.weight};
    }
};
}  // namespace minimal_vehicle::native
