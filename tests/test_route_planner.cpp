#include <gtest/gtest.h>

#include "tugline/route_planner.h"

using namespace tug;

namespace {
std::vector<std::string> ids(const MapData& m, const std::vector<int>& route) {
  std::vector<std::string> out;
  for (int i : route) out.push_back(m.nodes[static_cast<std::size_t>(i)].id);
  return out;
}
}  // namespace

TEST(RoutePlanner, FindsShortestRoute) {
  const MapData m = parseMap(
      "node A 0 0\nnode B 5 0\nnode C 10 0\nnode D 5 5\n"
      "edge A B\nedge B C\nedge A D\nedge D C\n");
  RoutePlanner p(m, 1.5);
  EXPECT_EQ(ids(m, p.plan(m.nodeIndex("A"), m.nodeIndex("C"))), (std::vector<std::string>{"A", "B", "C"}));
}

// Verifies: SR-008
TEST(RoutePlanner, NeverRoutesThroughNoEntryZone) {
  const MapData m = loadMapFile(std::string(TUGLINE_SOURCE_DIR) + "/maps/warehouse.map");
  RoutePlanner p(m, 1.5);
  const auto route = ids(m, p.plan(m.nodeIndex("M13"), m.nodeIndex("R13")));
  ASSERT_FALSE(route.empty());
  for (std::size_t i = 0; i + 1 < route.size(); ++i) {
    const bool direct = (route[i] == "M13" && route[i + 1] == "R13") || (route[i] == "R13" && route[i + 1] == "M13");
    EXPECT_FALSE(direct) << "route uses the blocked M13-R13 edge";
  }
  bool blocked_found = false;
  for (std::size_t e = 0; e < m.edges.size(); ++e) blocked_found |= p.edgeBlocked(e);
  EXPECT_TRUE(blocked_found);
}

TEST(RoutePlanner, CostIsTravelTimeNotDistance) {
  // The short way crosses a 0.2 m/s zone; the long way is faster.
  const MapData m = parseMap(
      "node A 0 0\nnode B 10 0\nnode U 0 4\nnode V 10 4\n"
      "edge A B\nedge A U\nedge U V\nedge V B\n"
      "zone SLOW speed 4 -1 6 1 0.2\n");
  RoutePlanner p(m, 1.5);
  EXPECT_EQ(ids(m, p.plan(m.nodeIndex("A"), m.nodeIndex("B"))), (std::vector<std::string>{"A", "U", "V", "B"}));
}

TEST(RoutePlanner, UnreachableAndTrivialRoutes) {
  const MapData m = parseMap("node A 0 0\nnode B 5 0\nnode C 9 9\nedge A B\n");
  RoutePlanner p(m, 1.5);
  EXPECT_TRUE(p.plan(m.nodeIndex("A"), m.nodeIndex("C")).empty());
  EXPECT_EQ(p.plan(m.nodeIndex("A"), m.nodeIndex("A")).size(), 1u);
  EXPECT_TRUE(p.plan(-1, 0).empty());
  EXPECT_TRUE(p.plan(0, 99).empty());
}
