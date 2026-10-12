// config.h - vehicle parameters. One place for every number the safety
// requirements depend on, so a reviewer can check them against the docs.
#pragma once

#include <vector>

namespace tug {

struct SafetyConfig {
  // Stopping model used to size the protective fields (SR-002).
  double reaction_time_s = 0.17;      // two scans (multiple sampling) + one cycle + drive lag + slack
  double protective_decel = 1.0;      // m/s^2, Category 2 controlled stop
  double field_margin_m = 0.10;       // extra length beyond the stopping distance
  double min_field_length_m = 0.30;
  double side_margin_m = 0.10;        // field width = vehicle width + 2 * side margin
  double warning_extra_m = 1.0;       // warning field extends this far past protective
  double slow_speed = 0.3;            // speed while something is in the warning field
  std::vector<double> band_speeds = {0.3, 0.8, 1.5};  // top speed of each field band

  // Object detection (SR-005).
  int min_cluster_points = 2;         // single returns are treated as noise
  double cluster_gap_m = 0.15;
  double max_scan_range_m = 10.0;

  // Resume and timeouts.
  double resume_clear_time_s = 1.0;   // SR-006
  double scan_timeout_s = 0.20;       // SR-013
  double heartbeat_timeout_s = 0.50;  // SR-014
  double feedback_timeout_s = 0.10;   // SR-021
  double imu_timeout_s = 0.10;
  double estop_signal_timeout_s = 0.10;  // SR-012
  double estop_discrepancy_s = 0.05;     // SR-011

  // Speed monitoring (SR-015, SR-016).
  double overspeed_tolerance = 0.10;
  double overspeed_time_s = 0.20;
  double tracking_error_limit = 0.25;
  double tracking_error_time_s = 0.30;

  // Rotation in place (SR-019).
  double rotation_margin_m = 0.15;

  // Boot (SR-020).
  double self_test_deadline_s = 2.0;
};

struct VehicleConfig {
  double length = 1.2;           // footprint, meters
  double width = 0.8;
  double track_width = 0.6;      // distance between drive wheels
  double ticks_per_meter = 4000.0;
  double max_speed = 1.5;
  double max_wheel_speed = 1.6;
  double max_yaw_rate = 1.0;     // rad/s
  double accel = 0.5;            // normal acceleration
  double plan_decel = 0.4;       // speed planner slows down using this
  double lateral_accel = 0.5;    // limits speed through curves
  double corner_speed = 0.4;     // speed through sharp junction turns
  double spin_rate = 0.6;        // rad/s for rotation in place
  double spin_accel = 1.0;
  double gyro_weight = 0.98;     // complementary filter weight on the gyro
  double dock_position_tol = 0.05;  // SR-017
  double dock_heading_tol = 0.0524;  // 3 degrees
  double control_period = 0.02;  // 50 Hz control loop
  bool nav_zone_awareness = true;  // test hook: lets scenarios prove the safety layer alone enforces zones
  SafetyConfig safety;

  double sweepRadius() const;  // radius swept when rotating in place
};

}  // namespace tug
