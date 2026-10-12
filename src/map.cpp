#include "tugline/map.h"

#include <fstream>
#include <sstream>
#include <stdexcept>

namespace tug {

int MapData::nodeIndex(const std::string& id) const {
  for (std::size_t i = 0; i < nodes.size(); ++i)
    if (nodes[i].id == id) return static_cast<int>(i);
  return -1;
}

const Station* MapData::station(int number) const {
  for (const Station& s : stations)
    if (s.number == number) return &s;
  return nullptr;
}

int MapData::nearestNode(Vec2 p, double max_distance) const {
  int best = -1;
  double best_d = max_distance;
  for (std::size_t i = 0; i < nodes.size(); ++i) {
    const double d = distance(p, nodes[i].pos);
    if (d <= best_d) {
      best_d = d;
      best = static_cast<int>(i);
    }
  }
  return best;
}

double MapData::speedLimitAt(Vec2 p, double vmax) const {
  double limit = vmax;
  for (const Zone& z : zones)
    if (z.rect.contains(p)) limit = std::min(limit, z.speed_limit);
  return limit;
}

std::string MapData::zoneNameAt(Vec2 p) const {
  std::string name;
  double limit = kInf;
  for (const Zone& z : zones) {
    if (z.rect.contains(p) && z.speed_limit < limit) {
      limit = z.speed_limit;
      name = z.name;
    }
  }
  return name;
}

bool MapData::inNoEntry(Vec2 p) const {
  for (const Zone& z : zones)
    if (z.kind == ZoneKind::NoEntry && z.rect.contains(p)) return true;
  return false;
}

namespace {

[[noreturn]] void fail(int line, const std::string& msg) {
  throw std::runtime_error("map line " + std::to_string(line) + ": " + msg);
}

double readNumber(std::istringstream& in, int line, const char* what) {
  double v = 0.0;
  if (!(in >> v)) fail(line, std::string("expected number for ") + what);
  return v;
}

Rect readRect(std::istringstream& in, int line) {
  Rect r;
  r.x0 = readNumber(in, line, "x0");
  r.y0 = readNumber(in, line, "y0");
  r.x1 = readNumber(in, line, "x1");
  r.y1 = readNumber(in, line, "y1");
  if (r.x1 <= r.x0 || r.y1 <= r.y0) fail(line, "rectangle must have x1 > x0 and y1 > y0");
  return r;
}

}  // namespace

MapData parseMap(const std::string& text) {
  MapData m;
  std::istringstream lines(text);
  std::string raw;
  int line_no = 0;
  struct PendingEdge {
    std::string a, b;
    int line;
  };
  struct PendingStation {
    int number;
    std::string node;
    bool conveyor;
    int line;
  };
  std::vector<PendingEdge> pending_edges;
  std::vector<PendingStation> pending_stations;

  while (std::getline(lines, raw)) {
    ++line_no;
    const auto hash = raw.find('#');
    if (hash != std::string::npos) raw.erase(hash);
    std::istringstream in(raw);
    std::string kind;
    if (!(in >> kind)) continue;
    if (kind == "bounds") {
      const Rect r = readRect(in, line_no);
      for (const Segment& s : r.edges()) m.walls.push_back(s);
    } else if (kind == "wall") {
      Segment s;
      s.a.x = readNumber(in, line_no, "x0");
      s.a.y = readNumber(in, line_no, "y0");
      s.b.x = readNumber(in, line_no, "x1");
      s.b.y = readNumber(in, line_no, "y1");
      m.walls.push_back(s);
    } else if (kind == "rack") {
      NamedRect r;
      if (!(in >> r.name)) fail(line_no, "rack needs a name");
      r.rect = readRect(in, line_no);
      m.racks.push_back(r);
    } else if (kind == "node") {
      Node n;
      if (!(in >> n.id)) fail(line_no, "node needs an id");
      if (m.nodeIndex(n.id) >= 0) fail(line_no, "duplicate node " + n.id);
      n.pos.x = readNumber(in, line_no, "x");
      n.pos.y = readNumber(in, line_no, "y");
      m.nodes.push_back(n);
    } else if (kind == "edge") {
      PendingEdge e{"", "", line_no};
      if (!(in >> e.a >> e.b)) fail(line_no, "edge needs two node ids");
      pending_edges.push_back(e);
    } else if (kind == "zone") {
      Zone z;
      std::string type;
      if (!(in >> z.name >> type)) fail(line_no, "zone needs a name and a type");
      if (type == "speed") z.kind = ZoneKind::Speed;
      else if (type == "pedestrian") z.kind = ZoneKind::Pedestrian;
      else if (type == "noentry") z.kind = ZoneKind::NoEntry;
      else fail(line_no, "unknown zone type " + type);
      z.rect = readRect(in, line_no);
      if (z.kind == ZoneKind::NoEntry) {
        z.speed_limit = 0.0;
      } else {
        z.speed_limit = readNumber(in, line_no, "speed limit");
        if (z.speed_limit <= 0.0) fail(line_no, "speed limit must be positive");
      }
      m.zones.push_back(z);
    } else if (kind == "station") {
      PendingStation s{0, "", false, line_no};
      std::string type;
      if (!(in >> s.number >> s.node >> type)) fail(line_no, "station needs NUMBER NODE TYPE");
      if (type != "conveyor" && type != "none") fail(line_no, "station type must be conveyor or none");
      if (s.number < 1 || s.number > 255) fail(line_no, "station number must be 1..255");
      s.conveyor = type == "conveyor";
      pending_stations.push_back(s);
    } else {
      fail(line_no, "unknown keyword " + kind);
    }
    std::string extra;
    if (in >> extra) fail(line_no, "unexpected text: " + extra);
  }

  for (const PendingEdge& pe : pending_edges) {
    Edge e;
    e.a = m.nodeIndex(pe.a);
    e.b = m.nodeIndex(pe.b);
    if (e.a < 0 || e.b < 0) fail(pe.line, "edge references unknown node");
    if (e.a == e.b) fail(pe.line, "edge connects a node to itself");
    e.length = distance(m.nodes[static_cast<std::size_t>(e.a)].pos, m.nodes[static_cast<std::size_t>(e.b)].pos);
    m.edges.push_back(e);
  }
  for (const PendingStation& ps : pending_stations) {
    Station s;
    s.number = ps.number;
    s.node = m.nodeIndex(ps.node);
    s.conveyor = ps.conveyor;
    if (s.node < 0) fail(ps.line, "station references unknown node " + ps.node);
    if (m.station(s.number)) fail(ps.line, "duplicate station number");
    m.stations.push_back(s);
  }
  return m;
}

MapData loadMapFile(const std::string& path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot open map file " + path);
  std::stringstream ss;
  ss << f.rdbuf();
  return parseMap(ss.str());
}

}  // namespace tug
