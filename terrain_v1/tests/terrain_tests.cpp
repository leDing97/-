#include "terrain.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace terrain;

#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while (false)

static Settings settings() {
    Settings c;
    c.side = 7;
    return c;
}

static Frame plane(double gradient = 0) {
    Frame f{{100,{}}, std::nullopt, {0,0,.5}};
    for (int j=-2; j<=2; ++j) for (int i=-2; i<=2; ++i)
        f.lidar.odom_points.push_back({.1*i+.05,.1*j+.05,.1*i*gradient});
    return f;
}

int main() try {
    constexpr int center = 24;
    const Intrinsics k{100,100,50,40};
    CHECK(!backproject(k, 60, 40, 0));
    auto ray = backproject(k, 60, 40, 2);
    CHECK(ray && std::abs(ray->x-.2)<1e-10);
    const Transform optical_to_base{{0,0,1, -1,0,0, 0,-1,0}, {0,0,.5}};
    auto p = optical_to_base.apply(*ray);
    CHECK(p.x==2 && p.y<0 && p.z==.5);

    for (const auto& [gradient, state] : {
            std::pair{0.,State::candidate}, std::pair{.3,State::caution},
            std::pair{.5,State::blocked}}) {
        const auto s = LocalMap(settings()).update(plane(gradient));
        const auto& c = s.cells[center];
        CHECK(c.state==state && c.fit_valid && c.roughness<1e-10);
        CHECK(std::abs(c.slope_deg-std::atan(gradient)*180/std::acos(-1.))<1e-8);
        CHECK(!s.cells[0].fit_valid && s.cells[0].state==State::unknown);
    }

    auto hole = plane();
    hole.lidar.odom_points[12].z = -.3;
    auto edges = LocalMap(settings()).update(hole);
    CHECK(edges.cells[center].state==State::blocked);
    CHECK(edges.cells[center+1].step>=.3);
    hole.lidar.odom_points[12].z = std::numeric_limits<double>::quiet_NaN();
    auto sparse = LocalMap(settings()).update(hole);
    CHECK(sparse.cells[center].sources==0);
    CHECK(sparse.cells[center+1].state==State::unknown);

    auto f = plane();
    f.depth = Scan{136,{{.05,.05,.32}}};
    auto reject = LocalMap(settings()).update(f);
    CHECK(!reject.depth_used && reject.cells[center].state==State::candidate);
    f.depth->stamp_ms = 65;
    LocalMap map(settings());
    auto conflict = map.update(f);
    CHECK(conflict.depth_used && conflict.cells[center].sources==3);
    CHECK(conflict.cells[center].state==State::blocked);
    CHECK(conflict.cells[center].age_ms==35);
    f.depth.reset();
    f.lidar = {516,{}};
    f.base.x = .11;
    auto shifted = map.update(f);
    CHECK(shifted.cells[center-1].sources==1 && shifted.origin_x==-2);
    f.lidar.stamp_ms = 551;
    CHECK(!map.update(f).cells[center-1].sources);

    f = plane();
    f.lidar.stamp_ms = 600;
    CHECK(map.update(f).lidar_used);
    f.pose_valid = false;
    f.lidar.stamp_ms++;
    CHECK(!map.update(f).pose_valid);
    f.pose_valid = true;
    f.lidar = {602,{}};
    CHECK(!map.update(f).cells[center].sources);
    bool rejected = false;
    try { map.update(f); } catch (const std::invalid_argument&) { rejected = true; }
    CHECK(rejected);
    std::cout << "geometry, fusion and time checks passed\n";
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
