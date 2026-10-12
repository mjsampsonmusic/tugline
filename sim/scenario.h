// scenario.h - scripted test scenarios run against the real controller code.
//
// A scenario names a map, a start node, a list of fleet jobs, people and
// boxes in the way, timed fault injections, and the expected outcome. The
// runner closes the loop: world -> CAN/serial -> Controller -> CAN -> plant.
// See the README for the file format.
#pragma once

#include <map>
#include <ostream>
#include <set>
#include <string>
#include <vector>

#include "tugline/can.h"
#include "world.h"

namespace tug::sim {

struct ScenarioEvent {
  double t = 0.0;
  std::string type;
  std::vector<std::string> args;
};

struct Expectation {
  std::string type;
  std::vector<std::string> args;
  int line = 0;
};

struct JobSpec {
  int station = 0;
  TransferAction action = TransferAction::None;
};

struct ScenarioSpec {
  std::string name;
  std::string description;
  std::string map_path;
  double duration = 120.0;
  std::string start_node;
  double start_heading_deg = 0.0;
  std::vector<JobSpec> jobs;
  std::vector<Pedestrian> pedestrians;
  std::vector<std::pair<std::string, Rect>> boxes;
  std::vector<ScenarioEvent> events;
  std::vector<Expectation> expects;
  std::vector<std::string> covers;
  std::set<int> silent_stations;
  std::set<std::string> disconnected;  // scanner, drives, imu, estop, fleet
  bool nav_zone_awareness = true;
  double dust = 0.0005;
  uint32_t seed = 1;
};

ScenarioSpec parseScenario(const std::string& text, const std::string& base_dir);
ScenarioSpec loadScenarioFile(const std::string& path);

struct RunSinks {
  std::ostream* telemetry = nullptr;  // CSV, one row per control cycle
  std::ostream* canlog = nullptr;     // candump -l format
  std::ostream* events = nullptr;     // controller event log
};

struct RunResult {
  bool passed = true;
  std::vector<std::string> failures;
  bool collision = false;
  double min_clearance = kInf;
  std::string nearest_object;
  double min_clearance_time = 0.0;
  int jobs_completed = 0;
  int jobs_failed = 0;
  std::string final_state;
  std::set<std::string> states_visited;
  std::set<std::string> faults_raised;
  std::map<std::string, double> zone_max_speed;
  std::set<std::string> zones_touched;  // any footprint corner inside
  double distance_m = 0.0;
  double max_speed = 0.0;
  std::vector<std::pair<double, double>> speed_trace;  // (t, true speed)
};

RunResult runScenario(const ScenarioSpec& spec, const RunSinks& sinks = {});

std::string formatSummary(const ScenarioSpec& spec, const RunResult& r);

}  // namespace tug::sim
