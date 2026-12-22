#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

namespace terrain {
using Millis = std::int64_t;
struct Point {
    double x, y, z;
};

// Row-major world_from_sensor. Use a distinct transform for each acquisition time.
struct Transform {
    std::array<double, 9> r{1,0,0, 0,1,0, 0,0,1};
    Point t{};
    Point apply(Point p) const;
};
struct Intrinsics {
    double fx, fy, cx, cy;
};
// Rectified optical coordinates: right, down, forward. Depth is axial Z in metres.
std::optional<Point> backproject(Intrinsics k, double u, double v, double z);

struct Scan {
    Millis stamp_ms;
    std::vector<Point> odom_points; // deskewed, self-filtered, gravity aligned
};
struct Frame {
    Scan lidar;
    std::optional<Scan> depth;
    Point base;                    // odom_from_base translation at lidar time
    double yaw_rad = 0;
    bool pose_valid = true;
};
struct Settings {
    int side = 72;
    double resolution = 0.1;
    Millis max_skew_ms = 35;
    Millis ttl_ms = 450;
    double max_step = 0.14;
    double max_slope_deg = 23;
    double max_roughness = 0.045;
};
enum class State { unknown, candidate, caution, blocked };
struct Cell {
    State state = State::unknown;
    double height = 0, span = 0, slope_deg = 0, roughness = 0, step = 0;
    int sources = 0;               // 1: lidar, 2: depth, 3: both
    Millis age_ms = 0;
    bool fit_valid = false;
};
struct Snapshot {
    Millis stamp_ms;
    int origin_x, origin_y;        // integer cell coordinates in odom
    bool pose_valid, lidar_used, depth_used;
    std::vector<Cell> cells;        // row-major, x fastest
};
class LocalMap {
public:
    explicit LocalMap(Settings settings = {});
    // Single writer, strictly increasing lidar time. A bad pose flushes history.
    Snapshot update(const Frame& frame);
private:
    struct Observation {
        Millis time = -1;
        double low = 0, high = 0;
    };
    using Evidence = std::array<Observation, 2>;
    Settings cfg_;
    Millis last_ = -1;
    int ox_ = 0, oy_ = 0;
    std::vector<Evidence> history_;
    void classify(Snapshot& snapshot) const;
};
} // namespace terrain
