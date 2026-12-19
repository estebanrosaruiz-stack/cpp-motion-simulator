#include "simulator.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>
namespace motion {
double wrap_angle(double a) {
    return std::remainder(a,2*pi);
}
double distance(Pose state, Point p) {
    return std::hypot(p.x-state.x,p.y-state.y);
}
Pose integrate(Pose s, Command c, double dt) {
    if (!(dt>0) || !std::isfinite(dt)) throw std::invalid_argument("invalid timestep");
    // Exact integration for constant v and angular velocity over one step.
    const double end=s.heading+c.omega*dt;
    if (std::abs(c.omega)<1e-10) {
        s.x += c.v*dt*std::cos(s.heading);
        s.y += c.v*dt*std::sin(s.heading);
    } else {
        const double r=c.v/c.omega;
        s.x += r*(std::sin(end)-std::sin(s.heading));
        s.y += r*(std::cos(s.heading)-std::cos(end));
    }
    s.heading=wrap_angle(end);
    return s;
}
Simulator::Simulator(Pose initial, std::vector<Point> waypoints, Config config)
    : state_(initial), points_(std::move(waypoints)),config_(config) {
    const auto positive=[](double x){return std::isfinite(x)&&x>0;};
    if (!positive(config_.dt)||!positive(config_.max_speed)||!positive(config_.max_turn)||
        !positive(config_.heading_gain)||!positive(config_.distance_gain)||!positive(config_.tolerance))
        throw std::invalid_argument("invalid simulation configuration");
    if (!std::isfinite(state_.x)||!std::isfinite(state_.y)||!std::isfinite(state_.heading))
        throw std::invalid_argument("invalid initial pose");
    for (auto p:points_) if (!std::isfinite(p.x)||!std::isfinite(p.y))
        throw std::invalid_argument("invalid waypoint");
    advance();
}
void Simulator::advance() {
    while (!finished() && distance(state_,points_[target_])<=config_.tolerance)
        ++target_;
}
Command Simulator::step() {
    Command c{};
    if (!finished()) {
        const auto p=points_[target_];
        const double error=wrap_angle(std::atan2(p.y-state_.y,p.x-state_.x)-state_.heading);
        c.omega=std::clamp(config_.heading_gain*error,-config_.max_turn,config_.max_turn);
        c.v=std::min(config_.max_speed,config_.distance_gain*distance(state_,p))*std::max(0.,std::cos(error));
        state_=integrate(state_,c,config_.dt);
        advance();
    }
    ++steps_;
    return c;
}
}
