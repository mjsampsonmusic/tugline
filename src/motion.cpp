#include "tugline/motion.h"

#include <algorithm>
#include <cmath>

namespace tug {

std::pair<double, double> DiffDrive::wheelSpeeds(double v, double w) const {
  const double half = track_width / 2.0;
  return {v - w * half, v + w * half};
}

std::pair<double, double> DiffDrive::bodyTwist(double left, double right) const {
  return {(left + right) / 2.0, (right - left) / track_width};
}

std::pair<double, double> DiffDrive::limitWheels(double left, double right, double max_wheel) {
  const double peak = std::max(std::fabs(left), std::fabs(right));
  if (peak <= max_wheel || peak <= 0.0) return {left, right};
  const double scale = max_wheel / peak;
  return {left * scale, right * scale};
}

double rateLimit(double current, double target, double accel, double decel, double dt) {
  if (target > current) return std::min(target, current + accel * dt);
  return std::max(target, current - decel * dt);
}

void PathFollower::setPath(std::vector<Vec2> points) {
  points_.clear();
  for (const Vec2& p : points) {
    if (points_.empty() || distance(points_.back(), p) > 1e-6) points_.push_back(p);
  }
  cum_.assign(points_.size(), 0.0);
  for (std::size_t i = 1; i < points_.size(); ++i) cum_[i] = cum_[i - 1] + distance(points_[i - 1], points_[i]);
  seg_ = 0;
  progress_ = 0.0;
}

void PathFollower::clear() {
  points_.clear();
  cum_.clear();
  seg_ = 0;
  progress_ = 0.0;
}

std::size_t PathFollower::segmentAt(double s) const {
  if (points_.size() < 2) return 0;
  const std::size_t last = points_.size() - 2;
  for (std::size_t i = 0; i < last; ++i)
    if (s < cum_[i + 1]) return i;
  return last;
}

Vec2 PathFollower::pointAt(double s) const {
  if (points_.empty()) return {};
  if (points_.size() == 1) return points_[0];
  const std::size_t i = segmentAt(s);
  const Vec2 a = points_[i], b = points_[i + 1];
  const double len = cum_[i + 1] - cum_[i];
  const Vec2 dir = (b - a) * (1.0 / len);
  return a + dir * (s - cum_[i]);
}

double PathFollower::headingAt(double s) const {
  if (points_.size() < 2) return 0.0;
  const std::size_t i = segmentAt(s);
  const Vec2 d = points_[i + 1] - points_[i];
  return std::atan2(d.y, d.x);
}

PathStatus PathFollower::update(const Pose& pose, double lookahead) {
  PathStatus st;
  if (!hasPath()) return st;
  const Vec2 p = pose.position();
  const std::size_t n = points_.size();
  constexpr double kSearchWindow = 3.0;

  std::size_t best = seg_;
  double best_d = kInf, best_t = 0.0;
  for (std::size_t i = seg_; i + 1 < n; ++i) {
    if (cum_[i] > progress_ + kSearchWindow) break;  // only look a short way ahead
    const Vec2 a = points_[i], b = points_[i + 1];
    const Vec2 ab = b - a;
    const double len2 = dot(ab, ab);
    double t = dot(p - a, ab) / len2;
    const bool last = i + 2 == n;
    t = std::max(t, 0.0);
    if (!last) t = std::min(t, 1.0);  // the last segment may overshoot the goal
    const double d = distance(p, a + ab * t);
    if (d < best_d - 1e-9) {
      best_d = d;
      best = i;
      best_t = t;
    }
  }
  seg_ = best;
  const Vec2 a = points_[seg_], b = points_[seg_ + 1];
  const double seg_len = cum_[seg_ + 1] - cum_[seg_];
  const Vec2 dir = (b - a) * (1.0 / seg_len);

  st.progress = cum_[seg_] + best_t * seg_len;
  progress_ = st.progress;
  st.remaining = length() - st.progress;
  st.cross_track = cross(dir, p - a);
  st.heading_error = wrapAngle(std::atan2(dir.y, dir.x) - pose.theta);

  const Vec2 target = toLocal(pose, pointAt(st.progress + lookahead));
  const double d2 = target.x * target.x + target.y * target.y;
  st.curvature = d2 > 1e-9 ? 2.0 * target.y / d2 : 0.0;

  constexpr double kCornerThreshold = 20.0 * kPi / 180.0;
  for (std::size_t j = seg_ + 1; j + 1 < n; ++j) {
    if (cum_[j] - st.progress > 10.0) break;
    const Vec2 in = points_[j] - points_[j - 1];
    const Vec2 out = points_[j + 1] - points_[j];
    const double turn = std::fabs(wrapAngle(std::atan2(out.y, out.x) - std::atan2(in.y, in.x)));
    if (turn > kCornerThreshold) {
      st.corner_distance = cum_[j] - st.progress;
      st.corner_angle = turn;
      break;
    }
  }
  return st;
}

Odometry::Odometry(double ticks_per_meter, double track_width, double gyro_weight)
    : ticks_per_meter_(ticks_per_meter), track_width_(track_width), gyro_weight_(gyro_weight) {}

void Odometry::reset(const Pose& pose) {
  pose_ = pose;
  enc_theta_ = pose.theta;
  fused_theta_ = pose.theta;
}

void Odometry::update(int left_ticks, int right_ticks, double yaw_rate, bool gyro_valid, double dt) {
  const double dl = left_ticks / ticks_per_meter_;
  const double dr = right_ticks / ticks_per_meter_;
  const double ds = (dl + dr) / 2.0;
  const double dth_enc = (dr - dl) / track_width_;
  enc_theta_ += dth_enc;

  const double before = fused_theta_;
  if (gyro_valid) {
    const double predicted = fused_theta_ + yaw_rate * dt;
    fused_theta_ = gyro_weight_ * predicted + (1.0 - gyro_weight_) * enc_theta_;
  } else {
    fused_theta_ += dth_enc;  // degrade to encoders alone
  }
  const double mid = before + (fused_theta_ - before) / 2.0;
  pose_.x += ds * std::cos(mid);
  pose_.y += ds * std::sin(mid);
  pose_.theta = wrapAngle(fused_theta_);
}

}  // namespace tug
