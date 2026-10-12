// geometry.h - small 2D math used by navigation, safety, and the simulator.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace tug {

constexpr double kPi = 3.14159265358979323846;
constexpr double kInf = std::numeric_limits<double>::infinity();

struct Vec2 {
  double x = 0.0;
  double y = 0.0;
};

inline Vec2 operator+(Vec2 a, Vec2 b) { return {a.x + b.x, a.y + b.y}; }
inline Vec2 operator-(Vec2 a, Vec2 b) { return {a.x - b.x, a.y - b.y}; }
inline Vec2 operator*(Vec2 a, double s) { return {a.x * s, a.y * s}; }
inline double dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
inline double cross(Vec2 a, Vec2 b) { return a.x * b.y - a.y * b.x; }
inline double norm(Vec2 a) { return std::hypot(a.x, a.y); }
inline double distance(Vec2 a, Vec2 b) { return norm(a - b); }

// Wraps an angle into (-pi, pi].
inline double wrapAngle(double a) {
  a = std::remainder(a, 2.0 * kPi);
  if (a <= -kPi) a += 2.0 * kPi;
  return a;
}

struct Pose {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  Vec2 position() const { return {x, y}; }
};

inline Vec2 toWorld(const Pose& p, Vec2 local) {
  const double c = std::cos(p.theta), s = std::sin(p.theta);
  return {p.x + c * local.x - s * local.y, p.y + s * local.x + c * local.y};
}

inline Vec2 toLocal(const Pose& p, Vec2 world) {
  const double c = std::cos(p.theta), s = std::sin(p.theta);
  const Vec2 d = world - p.position();
  return {c * d.x + s * d.y, -s * d.x + c * d.y};
}

struct Segment {
  Vec2 a;
  Vec2 b;
};

// Axis-aligned rectangle in world coordinates.
struct Rect {
  double x0 = 0.0, y0 = 0.0, x1 = 0.0, y1 = 0.0;
  bool contains(Vec2 p) const { return p.x >= x0 && p.x <= x1 && p.y >= y0 && p.y <= y1; }
  std::vector<Vec2> corners() const { return {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}}; }
  std::array<Segment, 4> edges() const {
    return {{{{x0, y0}, {x1, y0}}, {{x1, y0}, {x1, y1}}, {{x1, y1}, {x0, y1}}, {{x0, y1}, {x0, y0}}}};
  }
};

inline double distancePointSegment(Vec2 p, Vec2 a, Vec2 b) {
  const Vec2 ab = b - a;
  const double len2 = dot(ab, ab);
  if (len2 <= 0.0) return distance(p, a);
  const double t = std::clamp(dot(p - a, ab) / len2, 0.0, 1.0);
  return distance(p, a + ab * t);
}

inline bool segmentsIntersect(Vec2 p1, Vec2 p2, Vec2 q1, Vec2 q2) {
  const Vec2 r = p2 - p1, s = q2 - q1;
  const double denom = cross(r, s);
  const Vec2 qp = q1 - p1;
  if (std::fabs(denom) < 1e-12) {
    // Parallel. Treat collinear overlap as an intersection.
    if (std::fabs(cross(qp, r)) > 1e-12) return false;
    const double rr = dot(r, r);
    if (rr <= 0.0) return distancePointSegment(p1, q1, q2) < 1e-12;
    const double t0 = dot(qp, r) / rr;
    const double t1 = t0 + dot(s, r) / rr;
    return std::max(t0, t1) >= 0.0 && std::min(t0, t1) <= 1.0;
  }
  const double t = cross(qp, s) / denom;
  const double u = cross(qp, r) / denom;
  return t >= 0.0 && t <= 1.0 && u >= 0.0 && u <= 1.0;
}

inline bool segmentIntersectsRect(Vec2 a, Vec2 b, const Rect& r) {
  if (r.contains(a) || r.contains(b)) return true;
  for (const Segment& e : r.edges()) {
    if (segmentsIntersect(a, b, e.a, e.b)) return true;
  }
  return false;
}

// Ray from origin o along unit direction d. Returns hit distance in t.
inline bool raySegment(Vec2 o, Vec2 d, Vec2 a, Vec2 b, double& t) {
  const Vec2 s = b - a;
  const double denom = cross(d, s);
  if (std::fabs(denom) < 1e-12) return false;
  const Vec2 ao = a - o;
  const double tr = cross(ao, s) / denom;
  const double u = cross(ao, d) / denom;
  if (tr < 0.0 || u < 0.0 || u > 1.0) return false;
  t = tr;
  return true;
}

inline bool rayCircle(Vec2 o, Vec2 d, Vec2 c, double radius, double& t) {
  const Vec2 oc = o - c;
  const double b = dot(oc, d);
  const double cc = dot(oc, oc) - radius * radius;
  const double disc = b * b - cc;
  if (disc < 0.0) return false;
  const double sq = std::sqrt(disc);
  double t0 = -b - sq;
  if (t0 < 0.0) t0 = -b + sq;
  if (t0 < 0.0) return false;
  t = t0;
  return true;
}

// Corners of a rectangular vehicle footprint centered on the pose.
inline std::vector<Vec2> footprintCorners(const Pose& p, double length, double width) {
  const double hl = length / 2.0, hw = width / 2.0;
  return {toWorld(p, {hl, hw}), toWorld(p, {-hl, hw}), toWorld(p, {-hl, -hw}), toWorld(p, {hl, -hw})};
}

// Point inside a convex polygon given in either winding order.
inline bool pointInConvex(Vec2 p, const std::vector<Vec2>& poly) {
  if (poly.size() < 3) return false;
  bool pos = false, neg = false;
  for (size_t i = 0; i < poly.size(); ++i) {
    const Vec2 a = poly[i], b = poly[(i + 1) % poly.size()];
    const double c = cross(b - a, p - a);
    if (c > 1e-12) pos = true;
    if (c < -1e-12) neg = true;
    if (pos && neg) return false;
  }
  return true;
}

// Distance between two convex shapes. A shape with 2 points is a segment.
// Returns 0 when they touch or overlap.
inline double convexDistance(const std::vector<Vec2>& a, const std::vector<Vec2>& b) {
  auto edgesOf = [](const std::vector<Vec2>& poly) {
    std::vector<Segment> out;
    if (poly.size() == 2) {
      out.push_back({poly[0], poly[1]});
    } else {
      for (size_t i = 0; i < poly.size(); ++i) out.push_back({poly[i], poly[(i + 1) % poly.size()]});
    }
    return out;
  };
  const auto ea = edgesOf(a), eb = edgesOf(b);
  for (const auto& s : ea)
    for (const auto& q : eb)
      if (segmentsIntersect(s.a, s.b, q.a, q.b)) return 0.0;
  if (!a.empty() && pointInConvex(a[0], b)) return 0.0;
  if (!b.empty() && pointInConvex(b[0], a)) return 0.0;
  double best = kInf;
  for (const Vec2& p : a)
    for (const auto& q : eb) best = std::min(best, distancePointSegment(p, q.a, q.b));
  for (const Vec2& p : b)
    for (const auto& s : ea) best = std::min(best, distancePointSegment(p, s.a, s.b));
  return best;
}

}  // namespace tug
