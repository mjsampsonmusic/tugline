#include "tugline/route_planner.h"

#include <algorithm>
#include <queue>

namespace tug {

RoutePlanner::RoutePlanner(const MapData& map, double vmax)
    : map_(map), vmax_(vmax), edge_time_(map.edges.size(), 0.0), adjacency_(map.nodes.size()) {
  for (std::size_t i = 0; i < map.edges.size(); ++i) {
    const Edge& e = map.edges[i];
    const Vec2 a = map.nodes[static_cast<std::size_t>(e.a)].pos;
    const Vec2 b = map.nodes[static_cast<std::size_t>(e.b)].pos;
    double limit = vmax;
    bool blocked = false;
    // Implements: SR-008 (planner side: never route through a no-entry zone)
    for (const Zone& z : map.zones) {
      if (!segmentIntersectsRect(a, b, z.rect)) continue;
      if (z.kind == ZoneKind::NoEntry) blocked = true;
      else limit = std::min(limit, z.speed_limit);
    }
    edge_time_[i] = blocked ? kInf : e.length / limit;
    if (!blocked) {
      adjacency_[static_cast<std::size_t>(e.a)].push_back({e.b, i});
      adjacency_[static_cast<std::size_t>(e.b)].push_back({e.a, i});
    }
  }
}

std::vector<int> RoutePlanner::plan(int start, int goal) const {
  const int n = static_cast<int>(map_.nodes.size());
  if (start < 0 || goal < 0 || start >= n || goal >= n) return {};
  if (start == goal) return {start};
  const Vec2 goal_pos = map_.nodes[static_cast<std::size_t>(goal)].pos;
  auto heuristic = [&](int i) { return distance(map_.nodes[static_cast<std::size_t>(i)].pos, goal_pos) / vmax_; };

  std::vector<double> g(static_cast<std::size_t>(n), kInf);
  std::vector<int> parent(static_cast<std::size_t>(n), -1);
  using Item = std::pair<double, int>;  // (f = g + h, node)
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
  g[static_cast<std::size_t>(start)] = 0.0;
  open.push({heuristic(start), start});
  while (!open.empty()) {
    const auto [f, u] = open.top();
    open.pop();
    if (u == goal) break;
    if (f > g[static_cast<std::size_t>(u)] + heuristic(u) + 1e-9) continue;  // stale entry
    for (const auto& [v, edge] : adjacency_[static_cast<std::size_t>(u)]) {
      const double cand = g[static_cast<std::size_t>(u)] + edge_time_[edge];
      if (cand < g[static_cast<std::size_t>(v)]) {
        g[static_cast<std::size_t>(v)] = cand;
        parent[static_cast<std::size_t>(v)] = u;
        open.push({cand + heuristic(v), v});
      }
    }
  }
  if (g[static_cast<std::size_t>(goal)] == kInf) return {};
  std::vector<int> path;
  for (int v = goal; v != -1; v = parent[static_cast<std::size_t>(v)]) path.push_back(v);
  std::reverse(path.begin(), path.end());
  return path;
}

}  // namespace tug
