#include <stdexcept>
#include <iostream>
#include "nav2_jps_planner/jps_planner/jps_planner.h"
#include "nav2_core/global_planner.hpp"
#include "pluginlib/class_loader.hpp"

void check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
int main() {
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader("nav2_core", "nav2_core::GlobalPlanner");
  auto plugin = loader.createSharedInstance("nav2_jps_planner::JPSPlannerPlugin");
  check(bool(plugin), "Plugin loading failed");
  nav2_costmap_2d::Costmap2D map(20, 20, 1.0, 0.0, 0.0, 0);
  auto util = std::make_shared<JPS::MapUtil<2>>();
  util->setCostmap(&map);
  JPS::JPSPlanner<2> planner;
  planner.setMapUtil(util);
  JPS::Vecf<2> start(1.5, 1.5), goal(18.5, 18.5);
  check(!planner.plan(start, goal), "Uninitialized map must fail");
  for (bool jps : {true, false}) {
    map.resetMap(0, 0, 20, 20);
    planner.updateMap();
    check(planner.plan(start, goal, 1.0, jps), "Open map planning failed");
    check((planner.getPath().front()-start).norm() < 1e-9, "Wrong path start");
    check((planner.getPath().back()-goal).norm() < 1e-9, "Wrong path goal");
    check(planner.plan(start, start, 1.0, jps), "Same-cell planning failed");
    for (unsigned int y=0; y<20; ++y) map.setCost(10, y, 254);
    planner.updateMap();
    check(!planner.plan(start, goal, 1.0, jps), "Solid wall must block path");
    map.setCost(10, 10, 0);
    planner.updateMap();
    check(planner.plan(start, goal, 1.0, jps), "Wall opening planning failed");
    map.setCost(18, 18, 255);
    planner.updateMap();
    check(!planner.plan(start, goal, 1.0, jps), "Unknown goal must fail");
    check(!planner.plan(JPS::Vecf<2>(-0.1, 1.5), goal, 1.0, jps), "Outside start must fail");
  }
  check(!util->isOccupied(JPS::Veci<2>(-1, 0)), "Outside occupancy access");
  check(!util->isUnknown(JPS::Veci<2>(20, 0)), "Outside unknown access");
  std::cout << "Plugin loading and JPS/A* smoke tests passed\n";
}
