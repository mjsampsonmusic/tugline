#include <gtest/gtest.h>

#include <stdexcept>

#include "tugline/map.h"

using namespace tug;

namespace {
std::string mapPath() { return std::string(TUGLINE_SOURCE_DIR) + "/maps/warehouse.map"; }

void expectParseError(const std::string& text, const std::string& needle) {
  try {
    parseMap(text);
    FAIL() << "expected a parse error containing: " << needle;
  } catch (const std::runtime_error& e) {
    EXPECT_NE(std::string(e.what()).find(needle), std::string::npos) << e.what();
  }
}
}  // namespace

TEST(Map, LoadsDemoWarehouse) {
  const MapData m = loadMapFile(mapPath());
  EXPECT_EQ(m.nodes.size(), 12u);
  EXPECT_EQ(m.edges.size(), 15u);
  EXPECT_EQ(m.zones.size(), 3u);
  EXPECT_EQ(m.walls.size(), 4u);
  EXPECT_EQ(m.racks.size(), 6u);
  EXPECT_EQ(m.stations.size(), 4u);
  const Station* p1 = m.station(1);
  ASSERT_NE(p1, nullptr);
  EXPECT_TRUE(p1->conveyor);
  EXPECT_EQ(m.nodes[static_cast<std::size_t>(p1->node)].id, "P1");
  EXPECT_FALSE(m.station(3)->conveyor);
  EXPECT_EQ(m.station(99), nullptr);
}

TEST(Map, ZoneQueries) {
  const MapData m = loadMapFile(mapPath());
  EXPECT_DOUBLE_EQ(m.speedLimitAt({15, 3}, 1.5), 0.5);
  EXPECT_DOUBLE_EQ(m.speedLimitAt({28, 3}, 1.5), 1.0);
  EXPECT_DOUBLE_EQ(m.speedLimitAt({9, 3}, 1.5), 1.5);
  EXPECT_DOUBLE_EQ(m.speedLimitAt({21, 13}, 1.5), 0.0);
  EXPECT_EQ(m.zoneNameAt({15, 3}), "WALKWAY");
  EXPECT_EQ(m.zoneNameAt({9, 3}), "");
  EXPECT_TRUE(m.inNoEntry({21, 13}));
  EXPECT_FALSE(m.inNoEntry({15, 13}));
}

TEST(Map, OverlappingZonesUseLowestLimit) {
  const MapData m = parseMap(
      "zone A speed 0 0 10 10 1.0\n"
      "zone B pedestrian 4 4 6 6 0.4\n");
  EXPECT_DOUBLE_EQ(m.speedLimitAt({5, 5}, 1.5), 0.4);
  EXPECT_EQ(m.zoneNameAt({5, 5}), "B");
  EXPECT_DOUBLE_EQ(m.speedLimitAt({1, 1}, 1.5), 1.0);
}

TEST(Map, NearestNode) {
  const MapData m = loadMapFile(mapPath());
  EXPECT_EQ(m.nodes[static_cast<std::size_t>(m.nearestNode({9.1, 2.9}, 0.5))].id, "P1");
  EXPECT_EQ(m.nearestNode({11.5, 3}, 0.5), -1);
}

TEST(Map, CommentsAndBlankLinesAreIgnored) {
  const MapData m = parseMap("# header\n\nnode A 0 0   # trailing comment\nnode B 3 4\nedge A B\n");
  ASSERT_EQ(m.edges.size(), 1u);
  EXPECT_DOUBLE_EQ(m.edges[0].length, 5.0);
}

TEST(Map, ParseErrorsNameTheLine) {
  expectParseError("node A 0 0\nbogus 1 2\n", "line 2");
  expectParseError("node A 0 0\nedge A B\n", "unknown node");
  expectParseError("rack R 5 5 4 6\n", "x1 > x0");
  expectParseError("node A 0 0\nnode A 1 1\n", "duplicate node");
  expectParseError("zone Z fast 0 0 1 1 1.0\n", "unknown zone type");
  expectParseError("zone Z speed 0 0 1 1 -1\n", "positive");
  expectParseError("node A 0 0 extra\n", "unexpected text");
  expectParseError("node A 0 0\nstation 1 A sometimes\n", "station type");
  expectParseError("node A 0 0\nedge A A\n", "itself");
  expectParseError("node A x 0\n", "expected number");
}
