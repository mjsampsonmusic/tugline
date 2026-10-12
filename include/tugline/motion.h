// motion.h - motion control: differential drive kinematics, ramped speed
// commands, pure pursuit path following, and wheel/gyro odometry.
#pragma once

#include <utility>
#include <vector>

#include "tugline/geometry.h"

namespace tug {

struct DiffDrive {
  double track_width = 0.6;
  // Body speed (m/s) and yaw rate (rad/s) to left/right wheel speeds.
  std::pair<double, double> wheelSpeeds(double v, double w) const;
  // Inverse: wheel speeds back to body speed and yaw rate.
  std::pair<double, double> bodyTwist(double left, double right) const;
  // Scales both wheels down together so neither exceeds the limit.
  static std::pair<double, double> limitWheels(double left, double right, double max_wheel);
};

// Moves current toward target, never faster than accel (up) or decel (down).
double rateLimit(double current, double target, double accel, double decel, double dt);

struct PathStatus {
  double progress = 0.0;        // arc length of the closest point on the path
  double remaining = 0.0;       // arc length left to the end (negative after overshoot)
  double cross_track = 0.0;     // signed distance from the path, left positive
  double heading_error = 0.0;   // path direction minus vehicle heading
  double curvature = 0.0;       // pure pursuit curvature command (1/m)
  double corner_distance = kInf;  // distance to the next junction turn
  double corner_angle = 0.0;    // absolute turn angle at that junction
};

class PathFollower {
 public:
  void setPath(std::vector<Vec2> points);
  void clear();
  bool hasPath() const { return points_.size() >= 2; }
  double length() const { return cum_.empty() ? 0.0 : cum_.back(); }
  const std::vector<Vec2>& points() const { return points_; }

  PathStatus update(const Pose& pose, double lookahead);
  // Point at arc length s. Past the end, extends along the last segment.
  Vec2 pointAt(double s) const;
  double headingAt(double s) const;

 private:
  std::size_t segmentAt(double s) const;
  std::vector<Vec2> points_;
  std::vector<double> cum_;
  std::size_t seg_ = 0;
  double progress_ = 0.0;
};

// Dead reckoning from wheel encoders, with heading blended from the gyro by a
// complementary filter: the gyro is trusted over short periods (it does not
// see wheel slip), the encoders over long periods (they do not drift).
class Odometry {
 public:
  Odometry(double ticks_per_meter, double track_width, double gyro_weight);
  void reset(const Pose& pose);
  void update(int left_ticks, int right_ticks, double yaw_rate, bool gyro_valid, double dt);
  Pose pose() const { return pose_; }
  double encoderHeading() const { return enc_theta_; }

 private:
  double ticks_per_meter_;
  double track_width_;
  double gyro_weight_;
  Pose pose_;
  double enc_theta_ = 0.0;  // heading from encoders alone, unwrapped
  double fused_theta_ = 0.0;  // unwrapped fused heading
};

}  // namespace tug
