#include <gtest/gtest.h>

#include "tugline/safety.h"

using namespace tug;

namespace {
VehicleConfig cfg() { return VehicleConfig{}; }

// Scan points from a single circular object, using the real scanner layout
// (720 beams, 0.5 degree spacing, scanner at the vehicle center).
std::vector<Vec2> scanOfCircle(Vec2 center, double radius) {
  std::vector<Vec2> pts;
  for (int i = 0; i < 720; ++i) {
    const double a = (-180.0 + 0.5 * i) * kPi / 180.0;
    double t = 0;
    if (rayCircle({0, 0}, {std::cos(a), std::sin(a)}, center, radius, t)) pts.push_back({t * std::cos(a), t * std::sin(a)});
  }
  return pts;
}
}  // namespace

TEST(Fields, StoppingDistanceFormula) {
  EXPECT_DOUBLE_EQ(FieldSet::stoppingDistance(0.0, 0.17, 1.0), 0.0);
  EXPECT_NEAR(FieldSet::stoppingDistance(1.5, 0.17, 1.0), 1.5 * 0.17 + 1.125, 1e-12);
  EXPECT_DOUBLE_EQ(FieldSet::stoppingDistance(-1.0, 0.17, 1.0), 0.0);
}

// Verifies: SR-002
TEST(Fields, EveryProtectiveFieldCoversItsStoppingDistance) {
  const VehicleConfig c = cfg();
  const FieldSet f(c);
  ASSERT_EQ(f.bands().size(), c.safety.band_speeds.size());
  double prev = 0.0;
  for (const FieldBand& b : f.bands()) {
    const double need = FieldSet::stoppingDistance(b.v_top, c.safety.reaction_time_s, c.safety.protective_decel);
    EXPECT_GE(b.protective_length, need + c.safety.field_margin_m - 1e-12) << "band " << b.v_top;
    EXPECT_GE(b.protective_length, c.safety.min_field_length_m);
    EXPECT_GT(b.warning_length, b.protective_length);
    EXPECT_GT(b.protective_length, prev);  // nested: faster bands have longer fields
    prev = b.protective_length;
  }
}

TEST(Fields, BandSelection) {
  const FieldSet f(cfg());
  EXPECT_EQ(f.bandFor(0.0), 0);
  EXPECT_EQ(f.bandFor(0.3), 0);
  EXPECT_EQ(f.bandFor(0.31), 1);
  EXPECT_EQ(f.bandFor(1.5), 2);
  EXPECT_EQ(f.bandFor(9.0), 2);  // above the top band still uses the largest field
}

// Verifies: SR-001
TEST(Fields, ProtectiveFieldGeometry) {
  const FieldSet f(cfg());
  const double front = f.front();
  EXPECT_TRUE(f.inProtective(2, {front + 1.0, 0.0}));
  EXPECT_TRUE(f.inProtective(2, {front + 0.05, f.halfWidth() - 0.01}));
  EXPECT_FALSE(f.inProtective(2, {front + 0.5, f.halfWidth() + 0.01}));  // beside the corridor
  EXPECT_FALSE(f.inProtective(2, {-1.0, 0.0}));                           // behind the vehicle
  EXPECT_FALSE(f.inProtective(0, {front + 0.5, 0.0}));                    // past the short field
  EXPECT_TRUE(f.inWarning(0, {front + 0.5, 0.0}));
}

// Verifies: SR-001
TEST(Fields, ObjectInFieldIsDetectedPerBand) {
  const FieldSet f(cfg());
  const ObstacleDetector det(cfg().safety);
  const Detection d = det.evaluate(scanOfCircle({f.front() + 0.45, 0.0}, 0.10), f);
  EXPECT_EQ(d.clusters, 1);
  EXPECT_FALSE(d.protective_hit[0]);  // 0.30 m field
  EXPECT_TRUE(d.protective_hit[1]);
  EXPECT_TRUE(d.protective_hit[2]);
  EXPECT_TRUE(d.warning_hit[0]);
  EXPECT_NEAR(d.nearest_ahead, 0.35, 0.01);
}

// Verifies: SR-005
TEST(Fields, SmallestRequiredObjectIsSeenAtTheFarCornerOfTheLargestField) {
  const FieldSet f(cfg());
  const ObstacleDetector det(cfg().safety);
  const FieldBand& big = f.bands().back();
  const double r = 0.035;  // 70 mm diameter
  const Vec2 corner{f.front() + big.protective_length - r, f.halfWidth() - r};
  const auto pts = scanOfCircle(corner, r);
  EXPECT_GE(static_cast<int>(pts.size()), cfg().safety.min_cluster_points);
  const Detection d = det.evaluate(pts, f);
  EXPECT_TRUE(d.protective_hit.back());
}

// Verifies: SR-005
TEST(Fields, SingleReturnsAreNoise) {
  const FieldSet f(cfg());
  const ObstacleDetector det(cfg().safety);
  const std::vector<Vec2> pts{{f.front() + 0.3, 0.0}, {5.0, 5.0}, {-4.0, 2.0}};
  const Detection d = det.evaluate(pts, f);
  EXPECT_EQ(d.clusters, 0);
  EXPECT_EQ(d.noise_points, 3);
  EXPECT_FALSE(d.protective_hit[2]);
}

TEST(Fields, ClusterWrapsAroundTheEndOfTheScan) {
  const FieldSet f(cfg());
  const ObstacleDetector det(cfg().safety);
  // One point at the end of the scan and one at the start belong to the same object.
  const std::vector<Vec2> pts{{-2.0, -0.01}, {3.0, 3.0}, {3.05, 3.0}, {-2.0, 0.01}};
  const Detection d = det.evaluate(pts, f);
  EXPECT_EQ(d.clusters, 2);
  EXPECT_EQ(d.noise_points, 0);
}

// Verifies: SR-005
TEST(Fields, ConfirmNeedsTwoConsecutiveScans) {
  const FieldSet f(cfg());
  const ObstacleDetector det(cfg().safety);
  const Detection hit = det.evaluate(scanOfCircle({f.front() + 0.2, 0.0}, 0.1), f);
  const Detection clear = det.evaluate({}, f);
  EXPECT_FALSE(ObstacleDetector::confirm(clear, hit).protective_hit[0]);
  EXPECT_FALSE(ObstacleDetector::confirm(hit, clear).protective_hit[0]);
  EXPECT_TRUE(ObstacleDetector::confirm(hit, hit).protective_hit[0]);
}

TEST(Fields, NearestAnyMeasuresFromTheCenter) {
  const FieldSet f(cfg());
  const ObstacleDetector det(cfg().safety);
  const Detection d = det.evaluate(scanOfCircle({0.0, -1.0}, 0.1), f);
  EXPECT_NEAR(d.nearest_any, 0.9, 0.005);
  EXPECT_EQ(d.nearest_ahead, kInf);  // beside the vehicle, not in the corridor
}
