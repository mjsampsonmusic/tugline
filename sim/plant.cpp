#include "plant.h"

#include <algorithm>
#include <cmath>

namespace tug::sim {

Plant::Plant(const PlantConfig& cfg, const Pose& start) : cfg_(cfg), pose_(start) {}

bool Plant::receive(const CanFrame& frame, double t) {
  const auto cmd = DriveCommand::decode(frame);
  if (!cmd || (have_counter_ && cmd->counter == last_counter_)) {
    ++rejected_;
    return false;
  }
  have_counter_ = true;
  last_counter_ = cmd->counter;
  last_cmd_t_ = t;
  cmd_l_ = cmd->left_mmps / 1000.0;
  cmd_r_ = cmd->right_mmps / 1000.0;
  enable_ = cmd->enable;
  brake_ = cmd->brake;
  return true;
}

void Plant::wheel(double& v, double target, double dt) const {
  if (brake_) {
    v = v > 0 ? std::max(0.0, v - cfg_.brake_decel * dt) : std::min(0.0, v + cfg_.brake_decel * dt);
  } else if (!enable_) {
    v = v > 0 ? std::max(0.0, v - cfg_.coast_decel * dt) : std::min(0.0, v + cfg_.coast_decel * dt);
  } else {
    const double limit = cfg_.max_wheel_accel * dt;
    v += std::clamp((target - v) * dt / cfg_.motor_tau, -limit, limit);
  }
}

void Plant::step(double dt, double t) {
  if (last_cmd_t_ < 0.0 || t - last_cmd_t_ > cfg_.drive_watchdog_s) {
    enable_ = false;
    brake_ = true;
  }
  wheel(vl_, cmd_l_ * gain_, dt);
  wheel(vr_, cmd_r_ * gain_, dt);
  const double v = (vl_ + vr_) / 2.0;
  const double w = (vr_ - vl_) / cfg_.track_width;
  const double mid = pose_.theta + w * dt / 2.0;
  pose_.x += v * dt * std::cos(mid);
  pose_.y += v * dt * std::sin(mid);
  pose_.theta = wrapAngle(pose_.theta + w * dt);
  dist_l_ += vl_ * dt;
  dist_r_ += vr_ * dt;
}

WheelFeedback Plant::takeFeedback(Rng& rng) {
  WheelFeedback fb;
  const double tl = dist_l_ * (1.0 + cfg_.encoder_noise * rng.normal()) * cfg_.ticks_per_meter + tick_rem_l_;
  const double tr = dist_r_ * (1.0 + cfg_.encoder_noise * rng.normal()) * cfg_.ticks_per_meter + tick_rem_r_;
  const double il = std::round(tl), ir = std::round(tr);
  tick_rem_l_ = tl - il;
  tick_rem_r_ = tr - ir;
  fb.left_ticks = toI16(il);
  fb.right_ticks = toI16(ir);
  fb.left_mmps = toI16(vl_ * 1000.0);
  fb.right_mmps = toI16(vr_ * 1000.0);
  dist_l_ = 0.0;
  dist_r_ = 0.0;
  return fb;
}

ImuData Plant::imu(Rng& rng) {
  ImuData m;
  m.yaw_rate_mrad_s = toI16((yawRate() + cfg_.gyro_bias + cfg_.gyro_noise * rng.normal()) * 1000.0);
  m.counter = imu_counter_++;
  return m;
}

}  // namespace tug::sim
