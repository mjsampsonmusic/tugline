// Scenario regression suite: every file in scenarios/ is run through the full
// closed loop (world, scanner, CAN, controller, drives) and must pass all of
// its expectations. Adding a scenario file adds a test.
#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>
#include <stdexcept>

#include "scenario.h"

using namespace tug::sim;
namespace fs = std::filesystem;

namespace {
std::vector<std::string> scenarioFiles() {
  std::vector<std::string> out;
  for (const auto& e : fs::directory_iterator(fs::path(TUGLINE_SOURCE_DIR) / "scenarios"))
    if (e.path().extension() == ".scn") out.push_back(e.path().string());
  std::sort(out.begin(), out.end());
  return out;
}

std::string testName(const ::testing::TestParamInfo<std::string>& info) {
  return fs::path(info.param).stem().string();
}

class ScenarioTest : public ::testing::TestWithParam<std::string> {};
}  // namespace

TEST_P(ScenarioTest, MeetsExpectations) {
  const ScenarioSpec spec = loadScenarioFile(GetParam());
  ASSERT_FALSE(spec.expects.empty()) << "a scenario without expectations proves nothing";
  const RunResult r = runScenario(spec);
  EXPECT_TRUE(r.passed) << formatSummary(spec, r);
}

INSTANTIATE_TEST_SUITE_P(All, ScenarioTest, ::testing::ValuesIn(scenarioFiles()), testName);

TEST(ScenarioFormat, ThereAreScenarios) { EXPECT_GE(scenarioFiles().size(), 10u); }

TEST(ScenarioFormat, ParsesAllFields) {
  const ScenarioSpec s = parseScenario(
      "name demo\n"
      "description two words\n"
      "map m.map\n"
      "duration 12.5\n"
      "start H 90\n"
      "job 1 load\njob 2 unload\njob 3 none\n"
      "pedestrian p 0 0 1 1 0.5 3\n"
      "box b 0 0 1 1\n"
      "event 5 heartbeat_loss 1.0\n"
      "event 2 estop_press\n"
      "expect no_collision\n"
      "covers SR-001 SR-002\n"
      "option dust 0\noption seed 7\noption silent_station 1\noption nav_zone_awareness off\n"
      "option disconnect imu\n",
      "base");
  EXPECT_EQ(s.name, "demo");
  EXPECT_EQ(s.description, "two words");
  EXPECT_EQ(s.map_path, "base/m.map");
  EXPECT_DOUBLE_EQ(s.duration, 12.5);
  EXPECT_EQ(s.jobs.size(), 3u);
  EXPECT_EQ(s.jobs[1].action, tug::TransferAction::Unload);
  ASSERT_EQ(s.events.size(), 2u);
  EXPECT_EQ(s.events[0].type, "estop_press") << "events are sorted by time";
  EXPECT_EQ(s.covers.size(), 2u);
  EXPECT_EQ(s.seed, 7u);
  EXPECT_FALSE(s.nav_zone_awareness);
  EXPECT_TRUE(s.silent_stations.count(1));
  EXPECT_TRUE(s.disconnected.count("imu"));
}

TEST(ScenarioFormat, RejectsMistakes) {
  const char* bad[] = {
      "name x\nmap m\nstart A 0\nfrobnicate 1\n",
      "name x\nmap m\nstart A 0\nevent 1 explode\n",
      "name x\nmap m\nstart A 0\nexpect happiness\n",
      "name x\nmap m\nstart A 0\njob 1 juggle\n",
      "name x\nmap m\nstart A 0\nduration soon\n",
      "map m\nstart A 0\n",
      "name x\nmap m\nstart A 0\npedestrian p 0 0 1 1 0 0\n",
  };
  for (const char* text : bad) EXPECT_THROW(parseScenario(text, "."), std::runtime_error) << text;
}
