#include "world.h"

#include <algorithm>
#include <cmath>

namespace tug::sim {

bool Pedestrian::positionAt(double t, Vec2& pos) const {
  if (t < start_time) return false;
  const double len = distance(from, to);
  const double walked = (t - start_time) * speed;
  if (walked >= len) return false;
  pos = from + (to - from) * (walked / len);
  return true;
}

World::World(const MapData& map) {
  for (const Segment& w : map.walls) fixed_.push_back({"wall", w});
  for (const NamedRect& r : map.racks) {
    racks_.push_back({r.name, r.rect});
    for (const Segment& e : r.rect.edges()) fixed_.push_back({r.name, e});
  }
}

void World::addBox(const std::string& name, const Rect& rect) { boxes_.push_back({name, rect}); }

bool World::removeBox(const std::string& name) {
  const auto it = std::find_if(boxes_.begin(), boxes_.end(), [&](const Box& b) { return b.name == name; });
  if (it == boxes_.end()) return false;
  boxes_.erase(it);
  return true;
}

std::vector<uint16_t> World::scan(const Pose& pose, double t, Rng& rng, double dust_probability,
                                  const ScanGeometry& geo) const {
  std::vector<Vec2> people;
  std::vector<double> radii;
  for (const Pedestrian& p : pedestrians_) {
    Vec2 pos;
    if (p.positionAt(t, pos)) {
      people.push_back(pos);
      radii.push_back(p.radius);
    }
  }
  std::vector<Segment> box_edges;
  for (const Box& b : boxes_)
    for (const Segment& e : b.rect.edges()) box_edges.push_back(e);

  std::vector<uint16_t> ranges(static_cast<std::size_t>(geo.beams), 0);
  const Vec2 o = pose.position();
  for (int i = 0; i < geo.beams; ++i) {
    const double a = pose.theta + (geo.angle_min_deg + geo.angle_inc_deg * i) * kPi / 180.0;
    const Vec2 d{std::cos(a), std::sin(a)};
    double best = geo.max_range;
    double hit = 0.0;
    for (const NamedSegment& s : fixed_)
      if (raySegment(o, d, s.seg.a, s.seg.b, hit)) best = std::min(best, hit);
    for (const Segment& s : box_edges)
      if (raySegment(o, d, s.a, s.b, hit)) best = std::min(best, hit);
    for (std::size_t k = 0; k < people.size(); ++k)
      if (rayCircle(o, d, people[k], radii[k], hit)) best = std::min(best, hit);
    // Dust or reflections: an occasional single false return.
    if (dust_probability > 0.0 && rng.uniform() < dust_probability) best = std::min(best, 0.4 + 2.6 * rng.uniform());
    if (best >= geo.max_range) continue;
    const double noisy = std::max(0.001, best + geo.range_noise * rng.normal());
    ranges[static_cast<std::size_t>(i)] = static_cast<uint16_t>(std::lround(noisy * 1000.0));
  }
  return ranges;
}

double World::clearance(const Pose& pose, double length, double width, double t, std::string& nearest) const {
  const std::vector<Vec2> fp = footprintCorners(pose, length, width);
  double best = kInf;
  auto consider = [&](double d, const std::string& name) {
    if (d < best) {
      best = d;
      nearest = name;
    }
  };
  for (const NamedSegment& s : fixed_)
    if (s.name == "wall") consider(convexDistance(fp, {s.seg.a, s.seg.b}), s.name);
  for (const Box& r : racks_) consider(convexDistance(fp, r.rect.corners()), r.name);
  for (const Box& b : boxes_) consider(convexDistance(fp, b.rect.corners()), b.name);
  for (const Pedestrian& p : pedestrians_) {
    Vec2 pos;
    if (p.positionAt(t, pos)) consider(std::max(0.0, convexDistance(fp, {pos}) - p.radius), p.name);
  }
  return best;
}

}  // namespace tug::sim
