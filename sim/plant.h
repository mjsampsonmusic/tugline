// plant.h - the simulated vehicle hardware: two wheel drives with a motor
// lag, brakes, encoders, and a gyro. It accepts DRIVE_CMD frames the way a
// real drive would: frames with a bad CRC or a repeated counter are ignored,
// and if no valid command arrives for 100 ms the drive brakes on its own.
#pragma once

#include "tugline/can.h"
#include "tugline/geometry.h"
#include "world.h"

namespace tug::sim {

struct PlantConfig {
  double track_width = 0.6;
  double ticks_per_meter = 4000.0;
  double motor_tau = 0.05;        // first-order wheel speed lag
  double max_wheel_accel = 1.5;   // m/s^2
  double brake_decel = 1.5;
  double coast_decel = 0.3;
  double drive_watchdog_s = 0.10;
  double encoder_noise = 0.002;   // fraction of distance
  double gyro_noise = 0.002;      // rad/s
  double gyro_bias = 0.0003;      // rad/s
};

class Plant {
 public:
  Plant(const PlantConfig& cfg, const Pose& start);

  // Returns false if the drive rejected the frame.
  bool receive(const CanFrame& frame, double t);
  void step(double dt, double t);

  WheelFeedback takeFeedback(Rng& rng);
  ImuData imu(Rng& rng);

  Pose pose() const { return pose_; }
  double speed() const { return (vl_ + vr_) / 2.0; }
  double yawRate() const { return (vr_ - vl_) / cfg_.track_width; }
  bool braking() const { return brake_; }
  void setGain(double g) { gain_ = g; }
  uint32_t rejectedFrames() const { return rejected_; }

 private:
  void wheel(double& v, double target, double dt) const;

  PlantConfig cfg_;
  Pose pose_;
  double vl_ = 0.0, vr_ = 0.0;
  double cmd_l_ = 0.0, cmd_r_ = 0.0;
  bool enable_ = false, brake_ = true;
  bool have_counter_ = false;
  uint8_t last_counter_ = 0;
  double last_cmd_t_ = -1.0;
  double gain_ = 1.0;
  double dist_l_ = 0.0, dist_r_ = 0.0;  // traveled since the last feedback frame
  double tick_rem_l_ = 0.0, tick_rem_r_ = 0.0;
  uint8_t imu_counter_ = 0;
  uint32_t rejected_ = 0;
};

}  // namespace tug::sim
