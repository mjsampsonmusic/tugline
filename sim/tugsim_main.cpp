// tugsim - runs one or more scenario files and prints a verdict for each.
//
//   tugsim scenarios/pedestrian_crossing.scn --out runs/ped
//
// With --out, writes telemetry.csv, can.log (candump format), and events.log
// for the analysis tools in tools/.
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "scenario.h"

int main(int argc, char** argv) {
  std::vector<std::string> files;
  std::string out_dir;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--out" && i + 1 < argc) {
      out_dir = argv[++i];
    } else if (a == "-h" || a == "--help") {
      std::cout << "usage: tugsim SCENARIO.scn [more.scn ...] [--out DIR]\n";
      return 0;
    } else {
      files.push_back(a);
    }
  }
  if (files.empty()) {
    std::cerr << "usage: tugsim SCENARIO.scn [more.scn ...] [--out DIR]\n";
    return 2;
  }
  int failed = 0;
  for (const std::string& path : files) {
    try {
      const tug::sim::ScenarioSpec spec = tug::sim::loadScenarioFile(path);
      tug::sim::RunSinks sinks;
      std::ofstream tel, can, ev;
      if (!out_dir.empty()) {
        const std::filesystem::path dir =
            files.size() > 1 ? std::filesystem::path(out_dir) / spec.name : std::filesystem::path(out_dir);
        std::filesystem::create_directories(dir);
        tel.open(dir / "telemetry.csv");
        can.open(dir / "can.log");
        ev.open(dir / "events.log");
        sinks.telemetry = &tel;
        sinks.canlog = &can;
        sinks.events = &ev;
      }
      const tug::sim::RunResult r = tug::sim::runScenario(spec, sinks);
      std::cout << tug::sim::formatSummary(spec, r);
      if (!r.passed) ++failed;
    } catch (const std::exception& e) {
      std::cerr << path << ": " << e.what() << '\n';
      ++failed;
    }
  }
  return failed == 0 ? 0 : 1;
}
