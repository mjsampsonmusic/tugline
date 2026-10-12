// world.h - the simulated warehouse: walls, racks, extra boxes (a pallet left
// in an aisle), and pedestrians walking along straight lines. Produces the
// safety scanner's view and measures true clearance for test verdicts.
#pragma once

#include <cmath>
#include <cstdint>
#include <random>
#include <string>
#include <vector>

#include "tugline/geometry.h"
#include "tugline/map.h"

namespace tug::sim {

// Deterministic random numbers. Uses its own normal distribution so results
// match across standard libraries.
class Rng {
 public:
  explicit Rng(uint32_t seed) : gen_(seed) {}
  double uniform() { return (gen_() >> 5) * (1.0 / 134217728.0); }  // [0, 1)
  double normal() {
    if (has_spare_) {
      has_spare_ = false;
      return spare_;
    }
    double u1 = uniform(), u2 = uniform();
    if (u1 < 1e-300) u1 = 1e-300;
    const double r = std::sqrt(-2.0 * std::log(u1));
    spare_ = r * std::sin(2.0 * kPi * u2);
    has_spare_ = true;
    return r * std::cos(2.0 * kPi * u2);
  }

 private:
  std::mt19937 gen_;
  bool has_spare_ = false;
  double spare_ = 0.0;
};

struct Pedestrian {
  std::string name;
  Vec2 from;
  Vec2 to;
  double speed = 1.0;
  double start_time = 0.0;
  double radius = 0.25;
  // Present while walking from start_time until reaching `to`.
  bool positionAt(double t, Vec2& pos) const;
};

struct ScanGeometry {
  int beams = 720;
  double angle_min_deg = -180.0;
  double angle_inc_deg = 0.5;
  double max_range = 10.0;
  double range_noise = 0.005;
};

class World {
 public:
  explicit World(const MapData& map);

  void addBox(const std::string& name, const Rect& rect);
  bool removeBox(const std::string& name);
  void addPedestrian(const Pedestrian& p) { pedestrians_.push_back(p); }

  // Ranges in millimeters, 0 for no return. Scanner sits at the vehicle center.
  std::vector<uint16_t> scan(const Pose& pose, double t, Rng& rng, double dust_probability,
                             const ScanGeometry& geo = {}) const;

  // Smallest distance from the vehicle footprint to anything solid.
  double clearance(const Pose& pose, double length, double width, double t, std::string& nearest) const;

 private:
  struct NamedSegment {
    std::string name;
    Segment seg;
  };
  struct Box {
    std::string name;
    Rect rect;
  };
  std::vector<NamedSegment> fixed_;  // walls and rack edges
  std::vector<Box> racks_;
  std::vector<Box> boxes_;
  std::vector<Pedestrian> pedestrians_;
};

}  // namespace tug::sim
