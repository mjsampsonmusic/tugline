#include <gtest/gtest.h>

#include "tugline/motion.h"

using namespace tug;

TEST(DiffDrive, WheelSpeedsAndInverse) {
  const DiffDrive d{0.6};
  const auto [l, r] = d.wheelSpeeds(1.0, 0.5);
  EXPECT_NEAR(l, 0.85, 1e-12);
  EXPECT_NEAR(r, 1.15, 1e-12);
  const auto [v, w] = d.bodyTwist(l, r);
  EXPECT_NEAR(v, 1.0, 1e-12);
  EXPECT_NEAR(w, 0.5, 1e-12);
}

TEST(DiffDrive, WheelLimitKeepsTheTurnRatio) {
  const auto [l, r] = DiffDrive::limitWheels(1.0, 2.0, 1.6);
  EXPECT_NEAR(r, 1.6, 1e-12);
  EXPECT_NEAR(l, 0.8, 1e-12);
  const auto [l2, r2] = DiffDrive::limitWheels(0.5, -0.5, 1.6);
  EXPECT_DOUBLE_EQ(l2, 0.5);
  EXPECT_DOUBLE_EQ(r2, -0.5);
}

TEST(RateLimit, RampsUpAndDownAtTheirOwnRates) {
  EXPECT_NEAR(rateLimit(0.0, 1.0, 0.5, 2.0, 0.1), 0.05, 1e-12);
  EXPECT_NEAR(rateLimit(1.0, 0.0, 0.5, 2.0, 0.1), 0.8, 1e-12);
  EXPECT_DOUBLE_EQ(rateLimit(0.99, 1.0, 0.5, 2.0, 0.1), 1.0);  // never overshoots
}

TEST(PathFollower, StraightLineGeometry) {
  PathFollower f;
  f.setPath({{0, 0}, {10, 0}});
  const PathStatus on = f.update(Pose{2, 0, 0}, 1.0);
  EXPECT_NEAR(on.progress, 2.0, 1e-9);
  EXPECT_NEAR(on.remaining, 8.0, 1e-9);
  EXPECT_NEAR(on.curvature, 0.0, 1e-9);
  const PathStatus right = f.update(Pose{3, -0.2, 0}, 1.0);
  EXPECT_NEAR(right.cross_track, -0.2, 1e-9);  // right of the path is negative
  EXPECT_GT(right.curvature, 0.0);              // steer left, back toward it
}

TEST(PathFollower, DetectsTheNextCorner) {
  PathFollower f;
  f.setPath({{0, 0}, {5, 0}, {5, 5}});
  const PathStatus s = f.update(Pose{1, 0, 0}, 0.8);
  EXPECT_NEAR(s.corner_distance, 4.0, 1e-9);
  EXPECT_NEAR(s.corner_angle, kPi / 2, 1e-9);
}

TEST(PathFollower, PointAtExtendsPastTheEnds) {
  PathFollower f;
  f.setPath({{0, 0}, {4, 0}, {4, 3}});
  EXPECT_DOUBLE_EQ(f.length(), 7.0);
  const Vec2 past = f.pointAt(8.0);
  EXPECT_NEAR(past.x, 4.0, 1e-12);
  EXPECT_NEAR(past.y, 4.0, 1e-12);
  EXPECT_NEAR(f.headingAt(6.0), kPi / 2, 1e-12);
}

TEST(PathFollower, OvershootGivesNegativeRemaining) {
  PathFollower f;
  f.setPath({{0, 0}, {4, 0}});
  EXPECT_LT(f.update(Pose{4.05, 0, 0}, 0.5).remaining, 0.0);
}

// Regression: with a first leg longer than the search window, the follower
// stayed on the first leg after the corner and the vehicle circled the
// junction. Found in the nominal mission scenario during development.
TEST(PathFollower, MovesToTheNextLegAfterALongFirstLeg) {
  PathFollower f;
  f.setPath({{6, 13}, {2, 13}, {2, 8}});
  for (double x = 6.0; x > 2.3; x -= 0.1) f.update(Pose{x, 13, kPi}, 0.7);
  const PathStatus s = f.update(Pose{2.0, 12.5, -kPi / 2}, 0.7);
  EXPECT_GT(s.progress, 4.0);
  EXPECT_NEAR(s.cross_track, 0.0, 1e-9);
  EXPECT_NEAR(s.curvature, 0.0, 1e-6);
}

TEST(PathFollower, ProgressNeverMovesBackward) {
  PathFollower f;
  f.setPath({{0, 0}, {5, 0}, {5, 5}, {0, 5}});  // U-turn: the end comes back near the start
  double last = 0.0;
  for (double s = 0.0; s < 15.0; s += 0.2) {
    const Vec2 p = f.pointAt(s);
    const PathStatus st = f.update(Pose{p.x, p.y, f.headingAt(s)}, 0.6);
    EXPECT_GE(st.progress, last - 1e-9);
    last = st.progress;
  }
}

TEST(PathFollower, DropsDuplicatePoints) {
  PathFollower f;
  f.setPath({{0, 0}, {0, 0}, {3, 0}, {3, 0}});
  EXPECT_EQ(f.points().size(), 2u);
  f.setPath({{1, 1}});
  EXPECT_FALSE(f.hasPath());
}

TEST(Odometry, StraightAndTurning) {
  Odometry o(4000.0, 0.6, 0.98);
  o.reset(Pose{0, 0, 0});
  for (int i = 0; i < 50; ++i) o.update(80, 80, 0.0, true, 0.02);  // 50 x 2 cm
  EXPECT_NEAR(o.pose().x, 1.0, 1e-9);
  EXPECT_NEAR(o.pose().y, 0.0, 1e-9);
  // Spin in place: wheels opposite, gyro agrees.
  const double w = 0.5;
  const int ticks = static_cast<int>(w * 0.3 * 0.02 * 4000.0);  // 12 ticks per cycle
  const double w_actual = ticks / 4000.0 / 0.3 / 0.02;
  for (int i = 0; i < 100; ++i) o.update(-ticks, ticks, w_actual, true, 0.02);
  EXPECT_NEAR(o.pose().theta, w_actual * 2.0, 1e-6);
  EXPECT_NEAR(o.pose().x, 1.0, 1e-9);
}

TEST(Odometry, ComplementaryFilterRejectsGyroBias) {
  // Driving straight, gyro reports a constant 0.02 rad/s bias.
  Odometry fused(4000.0, 0.6, 0.98);
  fused.reset(Pose{});
  for (int i = 0; i < 3000; ++i) fused.update(40, 40, 0.02, true, 0.02);  // 60 s
  const double gyro_only_error = 0.02 * 60.0;  // 1.2 rad if the gyro were integrated alone
  EXPECT_LT(std::fabs(fused.pose().theta), 0.05);
  EXPECT_LT(std::fabs(fused.pose().theta), gyro_only_error / 20.0);
}

TEST(Odometry, FallsBackToEncodersWithoutGyro) {
  Odometry o(4000.0, 0.6, 0.98);
  o.reset(Pose{0, 0, 0});
  for (int i = 0; i < 10; ++i) o.update(-12, 12, 99.0, false, 0.02);  // gyro value ignored
  EXPECT_NEAR(o.pose().theta, 10 * (24 / 4000.0) / 0.6, 1e-9);
}
