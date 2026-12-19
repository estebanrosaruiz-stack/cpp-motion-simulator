#pragma once
#include <vector>
#include <cstddef>

namespace motion {
constexpr double pi = 3.14159265358979323846;
struct Pose { double x=0, y=0, heading=0; };
struct Point { double x=0, y=0; };
struct Command { double v=0, omega=0; };
struct Config {
    double dt=0.02, max_speed=1.2, max_turn=1.8;
    double heading_gain=2.4, distance_gain=1.5, tolerance=0.12;
};
double wrap_angle(double a);
double distance(Pose state, Point p);
Pose integrate(Pose state, Command cmd, double dt);
class Simulator {
public:
    Simulator(Pose initial, std::vector<Point> waypoints, Config config={});
    Command step();
    const Pose& pose() const { return state_; }
    std::size_t waypoint() const { return target_; }
    double time() const { return static_cast<double>(steps_)*config_.dt; }
    bool finished() const { return target_==points_.size(); }
private:
    void advance();
    Pose state_;
    std::vector<Point> points_;
    Config config_;
    std::size_t target_=0, steps_=0;
};
}
