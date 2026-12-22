#include "terrain.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace terrain {
namespace {
bool valid(Point p) {
    return std::abs(p.x) < 1e6 && std::abs(p.y) < 1e6 && std::abs(p.z) < 1e6;
}
}

Point Transform::apply(Point p) const {
    return {r[0]*p.x + r[1]*p.y + r[2]*p.z + t.x,
            r[3]*p.x + r[4]*p.y + r[5]*p.z + t.y,
            r[6]*p.x + r[7]*p.y + r[8]*p.z + t.z};
}

std::optional<Point> backproject(Intrinsics k, double u, double v, double z) {
    if (!(z > 0 && k.fx > 0 && k.fy > 0 && std::isfinite(k.fx) && std::isfinite(k.fy)))
        return std::nullopt;
    Point p{(u - k.cx)*z/k.fx, (v - k.cy)*z/k.fy, z};
    return valid(p) ? std::optional<Point>(p) : std::nullopt;
}

LocalMap::LocalMap(Settings c) : cfg_(c) {
    if (c.side < 3 || c.side > 2048 || !(c.resolution >= .001 && c.resolution <= 10)
        || c.max_skew_ms < 0 || c.ttl_ms < c.max_skew_ms
        || !(c.max_step > 0 && c.max_slope_deg > 0 && c.max_slope_deg < 90
             && c.max_roughness > 0))
        throw std::invalid_argument("invalid grid or risk settings");
    history_.resize(c.side * c.side);
}

Snapshot LocalMap::update(const Frame& f) {
    const auto now = f.lidar.stamp_ms;
    if (now <= last_) throw std::invalid_argument("non-increasing lidar timestamp");
    last_ = now;
    const int n = cfg_.side;
    const auto grid = [&](double v) { return int(std::floor(v / cfg_.resolution)); };
    const bool pose = f.pose_valid && valid(f.base) && std::isfinite(f.yaw_rad);
    Snapshot out{now, 0, 0, pose, false, false, std::vector<Cell>(n*n)};
    if (!pose) {
        history_.assign(n*n, Evidence{});
        return out;
    }
    out.origin_x = grid(f.base.x) - n/2;
    out.origin_y = grid(f.base.y) - n/2;
    if (out.origin_x != ox_ || out.origin_y != oy_) {
        // Move the window, not the terrain: copy only the overlapping world cells.
        std::vector<Evidence> moved(n*n);
        for (int y = 0; y < n; ++y) for (int x = 0; x < n; ++x) {
            int i = x + out.origin_x - ox_, j = y + out.origin_y - oy_;
            if (i >= 0 && j >= 0 && i < n && j < n)
                moved[y*n+x] = history_[j*n+i];
        }
        history_.swap(moved);
        ox_ = out.origin_x;
        oy_ = out.origin_y;
    }
    auto integrate = [&](const Scan& scan, int src) {
        bool accepted = false;
        for (Point p : scan.odom_points) {
            if (!valid(p)) continue;
            int x = grid(p.x) - ox_, y = grid(p.y) - oy_;
            if (x < 0 || y < 0 || x >= n || y >= n) continue;
            auto& obs = history_[y*n+x][src];
            if (scan.stamp_ms < obs.time) continue;
            if (obs.time != scan.stamp_ms) obs = {scan.stamp_ms, p.z, p.z};
            obs.low = std::min(obs.low, p.z);
            obs.high = std::max(obs.high, p.z);
            accepted = true;
        }
        return accepted;
    };
    out.lidar_used = integrate(f.lidar, 0);
    if (f.depth && f.depth->stamp_ms >= 0 &&
        std::abs(now - f.depth->stamp_ms) <= cfg_.max_skew_ms)
        out.depth_used = integrate(*f.depth, 1);

    for (int i = 0; i < n*n; ++i) {
        auto& c = out.cells[i];
        double high = 0;
        for (int s = 0; s < 2; ++s) {
            const auto& obs = history_[i][s];
            if (obs.time < 0 || now - obs.time > cfg_.ttl_ms) continue;
            high = c.sources ? std::max(high, obs.high) : obs.high;
            c.height = c.sources ? std::min(c.height, obs.low) : obs.low;
            c.age_ms = std::max(c.age_ms, now - obs.time);
            c.sources |= 1 << s;
        }
        c.span = high - c.height;
    }
    classify(out);
    return out;
}

void LocalMap::classify(Snapshot& out) const {
    const int n = cfg_.side;
    for (int y = 0; y < n; ++y) for (int x = 0; x < n; ++x) {
        auto& c = out.cells[y*n+x];
        if (!c.sources) continue;
        double mean = 0, dx = 0, dy = 0;
        int support = 0;
        for (int j = -1; j <= 1; ++j) for (int i = -1; i <= 1; ++i) {
            if (x+i < 0 || x+i >= n || y+j < 0 || y+j >= n) continue;
            const auto& q = out.cells[(y+j)*n + x+i];
            if (!q.sources) continue;
            ++support;
            mean += q.height;
            dx += i*q.height;
            dy += j*q.height;
            if (std::abs(i)+std::abs(j) == 1)
                c.step = std::max(c.step, std::abs(q.height - c.height));
        }
        // A measured obstacle wins even if the surrounding ground is unknown.
        if (c.span >= cfg_.max_step || c.step >= cfg_.max_step)
            c.state = State::blocked;
        if (support != 9) continue;
        c.fit_valid = true;
        // On a complete, centred 3x3 stencil, X, Y and the constant are orthogonal.
        mean /= 9;
        dx /= 6;
        dy /= 6;
        c.slope_deg = std::atan(std::hypot(dx, dy)/cfg_.resolution)*180/std::acos(-1.);
        double residual = 0;
        for (int j = -1; j <= 1; ++j) for (int i = -1; i <= 1; ++i) {
            double e = out.cells[(y+j)*n+x+i].height - (mean + i*dx + j*dy);
            residual += e*e;
        }
        c.roughness = std::sqrt(residual/9);
        const double risk = std::max({c.step/cfg_.max_step, c.span/cfg_.max_step,
                                     c.slope_deg/cfg_.max_slope_deg,
                                     c.roughness/cfg_.max_roughness});
        c.state = risk >= 1 ? State::blocked :
                  risk >= .55 ? State::caution : State::candidate;
    }
}
} // namespace terrain
