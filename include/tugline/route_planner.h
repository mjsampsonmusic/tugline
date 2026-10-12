// route_planner.h - A* search over the warehouse route graph.
//
// Cost is travel time, not distance: each edge costs its length divided by
// the lowest zone speed limit it crosses, so the planner will take a longer
// aisle to avoid a slow pedestrian crossing when that is faster. Edges that
// touch a no-entry zone are never used.
#pragma once

#include <vector>

#include "tugline/map.h"

namespace tug {

class RoutePlanner {
 public:
  RoutePlanner(const MapData& map, double vmax);

  // Node indices from start to goal inclusive. Empty when there is no route.
  std::vector<int> plan(int start, int goal) const;

  double edgeTime(std::size_t edge) const { return edge_time_[edge]; }
  bool edgeBlocked(std::size_t edge) const { return edge_time_[edge] == kInf; }

 private:
  const MapData& map_;
  double vmax_;
  std::vector<double> edge_time_;
  std::vector<std::vector<std::pair<int, std::size_t>>> adjacency_;  // (neighbor, edge index)
};

}  // namespace tug
