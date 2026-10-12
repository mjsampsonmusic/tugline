// map.h - the warehouse layout the vehicle navigates: route graph, zones,
// stations, and the fixed obstacles the simulator draws.
//
// Text format, one item per line ('#' starts a comment):
//   bounds X0 Y0 X1 Y1                     outer walls
//   wall X0 Y0 X1 Y1                       extra wall segment
//   rack NAME X0 Y0 X1 Y1                  fixed obstacle (racking, conveyors)
//   node ID X Y                            route graph node
//   edge A B                               two-way route segment
//   zone NAME speed|pedestrian|noentry X0 Y0 X1 Y1 [LIMIT_MPS]
//   station NUMBER NODE conveyor|none      dispatch target
#pragma once

#include <string>
#include <vector>

#include "tugline/geometry.h"

namespace tug {

enum class ZoneKind { Speed, Pedestrian, NoEntry };

struct Zone {
  std::string name;
  ZoneKind kind = ZoneKind::Speed;
  Rect rect;
  double speed_limit = 0.0;  // m/s; always 0 for no-entry zones
};

struct Node {
  std::string id;
  Vec2 pos;
};

struct Edge {
  int a = -1;
  int b = -1;
  double length = 0.0;
};

struct Station {
  int number = 0;
  int node = -1;
  bool conveyor = false;
};

struct NamedRect {
  std::string name;
  Rect rect;
};

struct MapData {
  std::vector<Node> nodes;
  std::vector<Edge> edges;
  std::vector<Zone> zones;
  std::vector<Segment> walls;
  std::vector<NamedRect> racks;
  std::vector<Station> stations;

  int nodeIndex(const std::string& id) const;
  const Station* station(int number) const;
  int nearestNode(Vec2 p, double max_distance) const;

  // Lowest speed limit of any zone containing p, or vmax if none.
  double speedLimitAt(Vec2 p, double vmax) const;
  // Name of the most restrictive zone containing p, or "" if none.
  std::string zoneNameAt(Vec2 p) const;
  bool inNoEntry(Vec2 p) const;
};

// Throws std::runtime_error naming the line number on bad input.
MapData parseMap(const std::string& text);
MapData loadMapFile(const std::string& path);

}  // namespace tug
