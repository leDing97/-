#include "terrain.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

using namespace terrain;
namespace {
// Synthetic surfaces exercise the map; this is not a LiDAR optics simulator.
double surface(double x, double y) {
    auto sq = [](double v) { return v*v; };
    double z = .025*std::sin(x*2 + y)*std::cos(y)
               + .78*std::exp(-sq((x-1.8)/1.65)-sq((y-2.25)/1.05))
               + .48*std::exp(-sq((x+2.85)/1.1)-sq((y+1.95)/.9));
    if (x > -.7 && x < 1.4 && y < -1.35)
        z += .085*std::sin(16*x)*std::sin(11*y);
    if (x > 1.6 && x < 2.5 && y > -1.65 && y < -.65) z -= .43;
    if (x > -2.8 && x < -1.4 && y > 1.3 && y < 2.5)
        z += .18*std::ceil((y-1.3)/.4);
    return z;
}

Frame demo(Millis t, Settings cfg) {
    const double phase = t*.0007;
    Point base{-.95 + .55*std::sin(phase), .1, .5};
    Frame frame{{t, {}}, Scan{t+7, {}}, base};
    const double d = cfg.resolution;
    const int half = cfg.side/2;
    for (int i = -half; i < half; ++i) for (int j = -half; j < half; ++j) {
        double x = (std::floor(base.x/d)+i+.5)*d;
        double y = (std::floor(base.y/d)+j+.5)*d;
        double forward = x-base.x, lateral = y-base.y;
        double range = std::hypot(forward, lateral);
        if (range > 3.6 || (x < -2 && y > .2 && y < .75)) continue;
        double z = surface(x,y);
        bool rock = std::hypot(x-.35,y-.12) < .35;
        if (range >= .65 || forward < .25 || std::abs(lateral) > .75*forward) {
            frame.lidar.odom_points.push_back({x,y,z});
            if (rock) frame.lidar.odom_points.push_back({x,y,z+.48});
        }
        if (forward > .25 && range < 2.7 && std::abs(lateral) < .82*forward)
            frame.depth->odom_points.push_back({x,y,z + (rock ? .48 : .004)});
    }
    return frame;
}

// A bounded, whitespace-delimited interchange for registered point pairs.
bool read_frame(std::istream& in, Frame& f) {
    in >> std::ws;
    if (in.eof()) return false;
    int valid, nl, nd;
    Millis td;
    if (!(in >> f.lidar.stamp_ms >> td >> valid >> f.base.x >> f.base.y >> f.base.z
          >> f.yaw_rad >> nl >> nd) || (valid != 0 && valid != 1) ||
        nl < 0 || nd < 0 || nl > 1000000 || nd > 1000000 || (nd && td < 0))
        throw std::runtime_error("bad frame header");
    f.pose_valid = valid;
    auto read = [&](Scan& scan, int count) {
        scan.odom_points.resize(count);
        for (auto& p : scan.odom_points)
            if (!(in >> p.x >> p.y >> p.z))
                throw std::runtime_error("truncated or invalid point");
    };
    read(f.lidar, nl);
    f.depth.reset();
    if (nd) {
        f.depth = Scan{td, {}};
        read(*f.depth, nd);
    }
    return true;
}

void write(const Snapshot& s, const Frame& f, Settings cfg, bool simulated) {
    const Point p = s.pose_valid ? f.base : Point{};
    std::cout << std::fixed << std::setprecision(4)
              << "{\"schema\":1,\"demo\":" << simulated << ",\"ms\":" << s.stamp_ms
              << ",\"n\":" << cfg.side << ",\"resolution\":" << cfg.resolution
              << ",\"origin\":[" << s.origin_x << ',' << s.origin_y << ']'
              << ",\"pose\":" << s.pose_valid << ",\"lidar\":" << s.lidar_used
              << ",\"depth\":" << s.depth_used
              << ",\"base\":[" << p.x << ',' << p.y << ',' << p.z << ','
              << (s.pose_valid ? f.yaw_rad : 0) << "],\"cells\":[";
    bool first = true;
    for (size_t i = 0; i < s.cells.size(); ++i) {
        const auto& c = s.cells[i];
        if (!c.sources) continue;
        if (!first) std::cout << ',';
        first = false;
        std::cout << '[' << i << ',' << int(c.state) << ',' << c.sources << ','
                  << c.height << ',' << c.span << ',' << c.slope_deg << ','
                  << c.roughness << ',' << c.step << ',' << c.age_ms << ','
                  << c.fit_valid << ']';
    }
    std::cout << "]}\n" << std::flush;
}
} // namespace

int main(int argc, char** argv) try {
    const bool simulated = argc == 2 && std::string(argv[1]) == "--demo";
    std::ifstream file;
    std::istream* source = &std::cin;
    if (!simulated) {
        if (argc != 3 || std::string(argv[1]) != "--replay")
            throw std::runtime_error("usage: terrain_stream --demo | --replay FILE|-");
        if (std::string(argv[2]) != "-") {
            file.open(argv[2]);
            if (!file) throw std::runtime_error("cannot open input");
            source = &file;
        }
    }
    Settings cfg;
    LocalMap map(cfg);
    Frame f{};
    Millis previous = -1;
    while (std::cout) {
        if (simulated) f = demo(previous < 0 ? 0 : previous+100, cfg);
        else if (!read_frame(*source, f)) break;
        if (previous >= 0 && (simulated || source == &file) && f.lidar.stamp_ms > previous)
            std::this_thread::sleep_for(std::chrono::milliseconds(
                std::min<Millis>(f.lidar.stamp_ms-previous, 1000)));
        auto snapshot = map.update(f);
        write(snapshot, f, cfg, simulated);
        previous = f.lidar.stamp_ms;
    }
    if (previous < 0) throw std::runtime_error("empty input");
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
