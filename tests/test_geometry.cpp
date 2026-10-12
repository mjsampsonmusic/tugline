#include <gtest/gtest.h>

#include "tugline/geometry.h"

using namespace tug;

TEST(Geometry, WrapAngleStaysInRange) {
  EXPECT_NEAR(wrapAngle(3 * kPi), kPi, 1e-12);
  EXPECT_NEAR(wrapAngle(-3 * kPi), kPi, 1e-12);
  EXPECT_NEAR(wrapAngle(2 * kPi + 0.1), 0.1, 1e-12);
  EXPECT_NEAR(wrapAngle(-0.1), -0.1, 1e-12);
  for (double a = -20.0; a < 20.0; a += 0.37) {
    const double w = wrapAngle(a);
    EXPECT_GT(w, -kPi - 1e-12);
    EXPECT_LE(w, kPi + 1e-12);
  }
}

TEST(Geometry, LocalWorldRoundTrip) {
  const Pose p{3.0, -2.0, 0.7};
  const Vec2 world{5.5, 1.25};
  const Vec2 back = toWorld(p, toLocal(p, world));
  EXPECT_NEAR(back.x, world.x, 1e-12);
  EXPECT_NEAR(back.y, world.y, 1e-12);
  const Vec2 ahead = toLocal(Pose{0, 0, kPi / 2}, {0, 2});
  EXPECT_NEAR(ahead.x, 2.0, 1e-12);
  EXPECT_NEAR(ahead.y, 0.0, 1e-12);
}

TEST(Geometry, DistancePointSegment) {
  EXPECT_NEAR(distancePointSegment({0, 1}, {-1, 0}, {1, 0}), 1.0, 1e-12);
  EXPECT_NEAR(distancePointSegment({3, 0}, {-1, 0}, {1, 0}), 2.0, 1e-12);
  EXPECT_NEAR(distancePointSegment({2, 2}, {1, 1}, {1, 1}), std::sqrt(2.0), 1e-12);
}

TEST(Geometry, SegmentsIntersect) {
  EXPECT_TRUE(segmentsIntersect({0, 0}, {2, 2}, {0, 2}, {2, 0}));
  EXPECT_FALSE(segmentsIntersect({0, 0}, {1, 0}, {0, 1}, {1, 1}));
  EXPECT_TRUE(segmentsIntersect({0, 0}, {2, 0}, {1, 0}, {3, 0}));   // collinear overlap
  EXPECT_FALSE(segmentsIntersect({0, 0}, {1, 0}, {2, 0}, {3, 0}));  // collinear gap
  EXPECT_TRUE(segmentsIntersect({0, 0}, {1, 0}, {1, 0}, {1, 5}));   // touching endpoint
}

TEST(Geometry, SegmentIntersectsRect) {
  const Rect r{0, 0, 2, 2};
  EXPECT_TRUE(segmentIntersectsRect({0.5, 0.5}, {1, 1}, r));  // inside
  EXPECT_TRUE(segmentIntersectsRect({-1, 1}, {3, 1}, r));     // crosses
  EXPECT_FALSE(segmentIntersectsRect({-1, 3}, {3, 3}, r));    // misses
}

TEST(Geometry, RayHitsSegmentAndCircle) {
  double t = 0;
  ASSERT_TRUE(raySegment({0, 0}, {1, 0}, {3, -1}, {3, 1}, t));
  EXPECT_NEAR(t, 3.0, 1e-12);
  EXPECT_FALSE(raySegment({0, 0}, {-1, 0}, {3, -1}, {3, 1}, t));  // behind
  ASSERT_TRUE(rayCircle({0, 0}, {1, 0}, {5, 0}, 1.0, t));
  EXPECT_NEAR(t, 4.0, 1e-12);
  ASSERT_TRUE(rayCircle({5, 0}, {1, 0}, {5, 0}, 1.0, t));  // from inside, exit point
  EXPECT_NEAR(t, 1.0, 1e-12);
  EXPECT_FALSE(rayCircle({0, 0}, {0, 1}, {5, 0}, 1.0, t));
}

TEST(Geometry, ConvexDistance) {
  const Rect a{0, 0, 1, 1}, b{3, 0, 4, 1}, c{0.5, 0.5, 2, 2};
  EXPECT_NEAR(convexDistance(a.corners(), b.corners()), 2.0, 1e-12);
  EXPECT_EQ(convexDistance(a.corners(), c.corners()), 0.0);
  EXPECT_EQ(convexDistance(a.corners(), {{0.5, 0.5}}), 0.0);  // point inside
  EXPECT_NEAR(convexDistance(a.corners(), {{2.0, 0.5}}), 1.0, 1e-12);
  EXPECT_NEAR(convexDistance(a.corners(), {{-1, 3}, {5, 3}}), 2.0, 1e-12);  // segment
}

TEST(Geometry, FootprintCornersFollowHeading) {
  const auto c = footprintCorners(Pose{0, 0, kPi / 2}, 2.0, 1.0);
  ASSERT_EQ(c.size(), 4u);
  // Front-left corner of a vehicle facing +y is at (-0.5, 1).
  EXPECT_NEAR(c[0].x, -0.5, 1e-12);
  EXPECT_NEAR(c[0].y, 1.0, 1e-12);
}
