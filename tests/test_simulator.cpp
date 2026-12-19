#include "simulator.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>
using namespace motion;
void check(bool v,const char* msg) {if(!v) throw std::runtime_error(msg);}
void near(double a,double b) {check(std::abs(a-b)<1e-9,"values differ");}
int main() {
    near(wrap_angle(3*pi/2),-pi/2);
    auto straight=integrate({}, {2,0},0.5);
    near(straight.x,1);near(straight.y,0);
    auto arc=integrate({}, {1,1},pi/2);
    near(arc.x,1);near(arc.y,1);near(arc.heading,pi/2);
    Config cfg;
    auto route=std::vector<Point>{{2,0},{2,2},{0,2}};
    Simulator a({},route,cfg),b({},route,cfg);
    for(int i=0;i<5000 && !a.finished();++i) {
        auto u=a.step(),v=b.step();
        near(u.v,v.v);near(u.omega,v.omega);
        near(a.pose().x,b.pose().x);near(a.pose().y,b.pose().y);
        check(u.v>=0 && u.v<=cfg.max_speed,"speed limits");
        check(std::abs(u.omega)<=cfg.max_turn,"turn limits");
    }
    check(a.finished() && b.finished(),"route did not finish");
    check(distance(a.pose(),route.back())<=cfg.tolerance,"end tolerance");
    Simulator zero({},{{0,0}});
    check(zero.finished(),"initial waypoint");
    near(zero.step().v,0);
    try {Config bad;bad.dt=-1;Simulator invalid({},route,bad);throw std::runtime_error("invalid config accepted");}
    catch(const std::invalid_argument&) {}
    std::cout<<"All simulator tests passed\n";
}
