#pragma once

#include "fixed_raster.hpp"
#include <algorithm>
#include <cmath>
#include <optional>
#include <unordered_map>
#include <vector>

namespace minimal_vehicle::native {

// One observation only. The grid remains owned by the caller.
struct LocalFitMetrics {
    std::size_t centres = 0, reused = 0, pixels = 0, scales = 0, chosen_radius_sum = 0;
    std::size_t surfaces = 0, pairs = 0, iterations = 0, rank = 0;
};

class LocalSurfaceView {
    struct Pixel { int x, y; };
    struct Surface {
        Point normal;
        double shift, angular_variance, intercept_variance;
    };
    struct Neighbourhood {
        std::vector<Pixel> walls;
        bool measured_free = false, near_wall = false, fitted = false;
        std::optional<Surface> surface;
    };
    struct Moments {
        double n = 0, x = 0, y = 0, xx = 0, xy = 0, yy = 0;
        double xr = 0, yr = 0, rr = 0;
        void add(double i, double j) {
            ++n; x += i; y += j;
            xx += i * i; xy += i * j; yy += j * j;
            const double r = i * i + j * j;
            xr += i * r; yr += j * r; rr += r * r;
        }
        void merge(const Moments& m) {
            n += m.n; x += m.x; y += m.y;
            xx += m.xx; xy += m.xy; yy += m.yy;
            xr += m.xr; yr += m.yr; rr += m.rr;
        }

        // Along a circular arc the normal offset varies linearly with
        // squared chord length. Evaluate at the centre, not the centroid.
        Surface fit(Point normal, double gap, double variance) const {
            const double mean = (normal.x * x + normal.y * y) / n;
            const double r = xx + yy;
            const double spread = rr - r * r / n;
            const double slope = (normal.x * xr + normal.y * yr - mean * r) / spread;
            // The ring contains the centre and at least two other cells,
            // hence its squared radii have nonzero spread. Propagate the
            // regression intercept variance at zero squared radius.
            const double mean_radius_sq = r / n;
            const double intercept_variance = variance * (1 / n + mean_radius_sq * mean_radius_sq / spread);
            // A quantized straight edge forms a staircase. Rounding errors
            // across its pixels can be correlated, so use the Cauchy-Schwarz
            // bound on their projection along the TLS tangent. Treating
            // them as independent gives a false second corridor direction.
            const double angular_variance = variance * n / gap;
            return {normal, mean - slope * mean_radius_sq, angular_variance, intercept_variance};
        }
    };

    const FixedGrid& grid_;
    int width_, height_;
    double resolution_, reach_;
    int radius_, loss_radius_;
    std::unordered_map<std::size_t, std::vector<Pixel>> tiles_;
    std::unordered_map<std::size_t, Neighbourhood> cache_;
    std::vector<Moments> rings_;
    LocalFitMetrics& metrics_;

    std::size_t index(Pixel p) const { return static_cast<std::size_t>(p.y) * width_ + p.x; }

    // Neighbouring centres share overlapping grid reads. Keep only stable
    // coordinates in each requested tile, never a copy of the whole grid.
    const std::vector<Pixel>& tile(int left, int bottom, int side) {
        auto [it, fresh] = tiles_.try_emplace(index({left, bottom}));
        auto& walls = it->second;
        if (!fresh) return walls;
        const int right = std::min(width_, left + side);
        for (int y = bottom; y < std::min(height_, bottom + side); ++y) {
            const auto* row = grid_.pixels.data() + index({0, y});
            metrics_.pixels += right - left;
            for (int x = left; x < right; ++x)
                if (row[x] == 4) walls.push_back({x, y});
        }
        return walls;
    }

    Neighbourhood& read(Pixel centre) {
        auto [it, fresh] = cache_.try_emplace(index(centre));
        auto& area = it->second;
        if (!fresh) {
            ++metrics_.reused;
            return area;
        }
        ++metrics_.centres;
        area.measured_free = grid_.pixels[index(centre)] == 1;
        ++metrics_.pixels;
        // One tile per radial span, including the competition margin.
        // Any local box thus intersects at most three tiles per axis.
        const int side = radius_ + 1;
        const int left = std::max(0, centre.x / side - 1) * side;
        const int bottom = std::max(0, centre.y / side - 1) * side;
        for (int y = bottom; y < height_ && y <= centre.y + side; y += side) {
            for (int x = left; x < width_ && x <= centre.x + side; x += side) {
                for (auto p : tile(x, y, side)) {
                    const int distance = std::max(std::abs(p.x - centre.x), std::abs(p.y - centre.y));
                    if (distance > side) continue;
                    area.walls.push_back(p);
                    area.near_wall |= distance <= loss_radius_;
                }
            }
        }
        return area;
    }

    // Prefix TLS fits use only the stored stable pixels. Stop growing at a
    // bend or another sheet instead of smoothing them into a single plane.
    std::optional<Surface> tangent(Pixel centre) {
        auto& area = read(centre);
        if (area.fitted) return area.surface;
        area.fitted = true;
        std::fill(rings_.begin(), rings_.end(), Moments{});
        for (auto p : area.walls) {
            const int x = p.x - centre.x, y = p.y - centre.y;
            const int ring = std::max(std::abs(x), std::abs(y));
            if (ring <= radius_) rings_[ring].add(x, y);
        }
        Moments m;
        int selected = 0;
        for (int r = 0; r <= radius_; ++r) {
            // Adjacent samples can each lie a cell from the same intervening
            // point. Beyond that gap there is no local continuity evidence.
            if (!rings_[r].n) {
                if (r && !rings_[r - 1].n) break;
                continue;
            }
            m.merge(rings_[r]);
            if (m.n < 3) continue; // Two points cannot validate a line.
            ++metrics_.scales;
            const double xx = m.xx - m.x * m.x / m.n, yy = m.yy - m.y * m.y / m.n;
            const double xy = m.xy - m.x * m.y / m.n;
            const double gap = std::hypot(xx - yy, 2 * xy);
            const double minor = (xx + yy - gap) * .5;
            // One uniformly quantized cell coordinate has variance 1/12.
            constexpr double variance = 1. / 12;
            if (minor > variance * m.n || gap <= variance * m.n) break;
            const double angle = .5 * std::atan2(2 * xy, xx - yy);
            const Point normal{-std::sin(angle), std::cos(angle)};
            const auto surface = m.fit(normal, gap, variance);
            if (std::abs(surface.shift) > .5) break;
            area.surface = surface;
            selected = r;
        }
        if (area.surface) {
            ++metrics_.surfaces;
            metrics_.chosen_radius_sum += selected;
        }
        return area.surface;
    }

public:
    struct Match {
        Point normal;
        double residual, angular_variance, surface_variance_m2;
        std::size_t support;
    };
    struct Observation {
        bool conflict = false;
        std::optional<Match> match{};
    };

    LocalSurfaceView(const FixedGrid& grid, double resolution, LocalFitMetrics& metrics)
        : grid_(grid), width_(grid.extent.upper.x - grid.extent.lower.x),
          height_(grid.extent.upper.y - grid.extent.lower.y), resolution_(resolution),
          // Existing local association envelope (about 5 degrees at 4 m).
          reach_(.36 / resolution), radius_(static_cast<int>(std::ceil(reach_))),
          loss_radius_(static_cast<int>(std::ceil(.12 / resolution))),
          rings_(radius_ + 1), metrics_(metrics) {}

    Observation observe(Point hit) {
        const double u = (hit.x - grid_.origin.x) / resolution_;
        const double v = (hit.y - grid_.origin.y) / resolution_;
        if (!(u >= 0 && u < width_ && v >= 0 && v < height_)) return {};
        const Pixel cell{static_cast<int>(u), static_cast<int>(v)};
        const auto& area = read(cell);
        Observation out{area.measured_free && !area.near_wall};
        double best = reach_ * reach_;
        std::optional<Pixel> nearest;
        const auto squared_distance = [&](Pixel p) {
            const double x = p.x + .5 - u, y = p.y + .5 - v;
            return x * x + y * y;
        };
        for (auto p : area.walls) {
            const double d = squared_distance(p);
            if (d < best) { best = d; nearest = p; }
        }
        if (!nearest) return out;
        const auto surface = tangent(*nearest);
        if (!surface) return out;
        const auto n = surface->normal;
        const double x = nearest->x + .5 - u, y = nearest->y + .5 - v;
        // Do not extrapolate beyond an endpoint or choose between two
        // sheets whose distances overlap within one cell of quantization.
        const double along = x * n.y - y * n.x;
        if (std::abs(along) > 1) return out;
        const double limit = std::sqrt(best) + 1;
        for (auto p : area.walls) {
            if (squared_distance(p) > limit * limit) continue;
            if (std::abs((p.x - nearest->x) * n.x + (p.y - nearest->y) * n.y) >= 2) return out;
        }
        // Angular error enters the normal residual through the tangential
        // distance from the selected cell centre to this measurement.
        const double variance = surface->intercept_variance + along * along * surface->angular_variance;
        out.match = Match{n, resolution_ * (n.x * x + n.y * y + surface->shift),
                          surface->angular_variance, resolution_ * resolution_ * variance, index(*nearest)};
        return out;
    }
};
}  // namespace minimal_vehicle::native
