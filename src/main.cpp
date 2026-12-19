#include "simulator.hpp"
#include <exception>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <vector>
#include <sstream>
#include <stdexcept>
#include <cmath>

std::vector<motion::Point> read_route(const char* path) {
    std::ifstream input(path);
    if (!input) throw std::runtime_error("Cannot open route");
    std::vector<motion::Point> route;
    std::string line;
    while (std::getline(input, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty() || line == "x,y") continue;
        std::istringstream row(line);
        motion::Point p;
        char comma;
        if (!(row >> p.x >> comma >> p.y) || comma != ',' ||
            !std::isfinite(p.x) || !std::isfinite(p.y))
            throw std::runtime_error("Invalid route row: " + line);
        row >> std::ws;
        if (!row.eof()) throw std::runtime_error("Unexpected route data: " + line);
        route.push_back(p);
    }
    if (route.empty()) throw std::runtime_error("Route has no waypoints");
    return route;
}

int main(int argc,char** argv) {
    if (argc>3) {std::cerr<<"Usage: simulator [output.csv] [route.csv]\n";return 2;}
    const char* path=argc>=2?argv[1]:"trajectory.csv";
    std::vector<motion::Point> route{{3,0},{3,2},{0,2},{0,0}};
    try {
        if (argc == 3) route = read_route(argv[2]);
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 2;
    }
    std::ofstream out(path);
    if (!out) {std::cerr<<"Cannot open output file\n";return 2;}

    motion::Simulator sim({},route);
    out<<"time,x,y,heading,v,omega,waypoint\n"<<std::fixed<<std::setprecision(7);
    const auto write=[&](motion::Command c) {
        auto s=sim.pose();
        out<<sim.time()<<','<<s.x<<','<<s.y<<','<<s.heading<<','<<c.v<<','<<c.omega<<','<<sim.waypoint()<<'\n';
    };
    write({});
    for (int i=0;i<10000 && !sim.finished();++i) write(sim.step());
    if (!out) {std::cerr<<"Write failed\n";return 2;}
    std::cout<<"Waypoints reached: "<<sim.waypoint()<<"/"<<route.size()
             <<"; simulated time: "<<sim.time()<<" seconds\n";
    return sim.finished()?0:1;
}
