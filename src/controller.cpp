#include "tugline/controller.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <tuple>

namespace tug {

const char* jobPhaseName(JobPhase p) {
  switch (p) {
    case JobPhase::None: return "NONE";
    case JobPhase::Spin: return "SPIN";
    case JobPhase::Drive: return "DRIVE";
    case JobPhase::Settle: return "SETTLE";
    case JobPhase::Transfer: return "TRANSFER";
  }
  return "UNKNOWN";
}

namespace {
const char* actionName(TransferAction a) {
  switch (a) {
    case TransferAction::Load: return "LOAD";
    case TransferAction::Unload: return "UNLOAD";
    default: return "NONE";
  }
}
}  // namespace

Controller::Controller(const VehicleConfig& cfg, MapData map)
    : cfg_(cfg),
      map_(std::move(map)),
      planner_(map_, cfg.max_speed),
      safety_(cfg_, map_),
      diff_{cfg.track_width},
      odom_(cfg.ticks_per_meter, cfg.track_width, cfg.gyro_weight),
      estop_(cfg.safety),
      speed_mon_(cfg.safety) {}

void Controller::setInitialPose(const Pose& pose) { odom_.reset(pose); }

void Controller::log(double t, const std::string& line) {
  char stamp[32];
  std::snprintf(stamp, sizeof stamp, "%9.3f ", t);
  events_.push_back(stamp + line);
}

std::vector<std::string> Controller::takeEvents() {
  std::vector<std::string> out;
  out.swap(events_);
  return out;
}

void Controller::transition(StateEvent e, double t, const std::string& why) {
  const VehicleState from = sm_.state();
  if (sm_.handle(e)) {
    std::string line = std::string("STATE ") + stateName(from) + " -> " + stateName(sm_.state()) + " (" +
                       eventName(e) + ")";
    if (!why.empty()) line += " " + why;
    log(t, line);
  }
}

void Controller::decodeInputs(double t, const ControllerInputs& in, bool& wheel_fresh, WheelFeedback& wheel) {
  for (const CanFrame& f : in.frames) {
    switch (f.id) {
      case canid::kEStop:
        if (auto m = EStopStatus::decode(f)) estop_.onFrame(*m, t);
        break;
      case canid::kWheelFeedback:
        if (auto m = WheelFeedback::decode(f)) {
          wheel = *m;
          wheel_fresh = true;
          last_wheel_t_ = t;
          v_meas_ = (m->left_mmps + m->right_mmps) / 2000.0;
        }
        break;
      case canid::kImu:
        if (auto m = ImuData::decode(f)) {
          yaw_rate_ = m->yaw_rate_mrad_s / 1000.0;
          last_imu_t_ = t;
        }
        break;
      case canid::kFleetHeartbeat:
        if (Heartbeat::decode(f)) last_hb_t_ = t;
        break;
      case canid::kFleetCommand:
        if (auto m = FleetCommand::decode(f)) fleet_cmds_.push_back(*m);
        break;
      case canid::kPlcToAgv:
        if (auto m = PlcToAgv::decode(f)) handshake_.onPlcFrame(*m, t);
        break;
      default:
        break;
    }
  }

  if (!in.serial.empty()) {
    const auto scans = scan_decoder_.feed(in.serial);
    if (!scans.empty()) {
      const ScanFrame& s = scans.back();
      scan_points_.clear();
      const double a0 = s.angle_min_cdeg / 100.0 * kPi / 180.0;
      const double inc = s.angle_inc_cdeg / 100.0 * kPi / 180.0;
      for (std::size_t i = 0; i < s.ranges_mm.size(); ++i) {
        const double r = s.ranges_mm[i] / 1000.0;
        if (r <= 0.0 || r >= cfg_.safety.max_scan_range_m) continue;
        const double a = a0 + inc * static_cast<double>(i);
        scan_points_.push_back({r * std::cos(a), r * std::sin(a)});
      }
      have_scan_ = true;
      last_scan_t_ = t;
    }
    if (scan_decoder_.crcErrors() + scan_decoder_.framingErrors() > crc_errors_seen_) {
      crc_errors_seen_ = scan_decoder_.crcErrors() + scan_decoder_.framingErrors();
      last_crc_t_ = t;
    }
  }
}

void Controller::updateFaults(double t) {
  const bool booted = sm_.state() != VehicleState::Boot;
  const SafetyConfig& s = cfg_.safety;

  diag_.set(fault::kEStopDiscrepancy, estop_.discrepancy(), t);
  diag_.set(fault::kEStopSignalLost, estop_.signalLost(), t);
  diag_.set(fault::kScanStale, booted && t - last_scan_t_ > s.scan_timeout_s, t);
  diag_.set(fault::kScanCrcError, t - last_crc_t_ < 1.0, t);
  diag_.set(fault::kFleetCommsLost, booted && t - last_hb_t_ > s.heartbeat_timeout_s, t);
  diag_.set(fault::kImuLost, booted && t - last_imu_t_ > s.imu_timeout_s, t);
  // Implements: SR-021 (latched: cleared only by a fault reset)
  if (booted && t - last_wheel_t_ > s.feedback_timeout_s) diag_.raise(fault::kDriveFeedbackLost, t);
  if (speed_mon_.overspeed()) diag_.raise(fault::kOverspeed, t);
  if (speed_mon_.trackingFault()) diag_.raise(fault::kDriveTracking, t);
}

bool Controller::tryFaultReset(double t) {
  speed_mon_.reset();
  diag_.clear(fault::kOverspeed, t);
  diag_.clear(fault::kDriveTracking, t);
  if (t - last_wheel_t_ <= cfg_.safety.feedback_timeout_s) diag_.clear(fault::kDriveFeedbackLost, t);
  const bool inputs_ok = have_scan_ && t - last_wheel_t_ <= cfg_.safety.feedback_timeout_s &&
                         t - last_imu_t_ <= cfg_.safety.imu_timeout_s && estop_.everReceived();
  if (inputs_ok) diag_.clear(fault::kSelfTestFailed, t);
  const bool blocked = diag_.active(fault::kOverspeed) || diag_.active(fault::kDriveTracking) ||
                       diag_.active(fault::kDriveFeedbackLost) || diag_.active(fault::kSelfTestFailed);
  if (blocked) {
    log(t, "RESET refused: critical fault still active");
    return false;
  }
  transition(StateEvent::FaultReset, t);
  return true;
}

void Controller::startJob(uint8_t station, TransferAction action, double t) {
  const Station* st = map_.station(station);
  const Pose pose = odom_.pose();
  const int start = map_.nearestNode(pose.position(), 0.5);
  std::vector<int> route;
  if (st && start >= 0) route = planner_.plan(start, st->node);
  if (route.empty()) {
    diag_.raise(fault::kRouteNotFound, t);
    ++jobs_failed_;
    log(t, "JOB REJECTED station=" + std::to_string(station) + " (no route)");
    return;
  }
  diag_.clear(fault::kRouteNotFound, t);

  std::vector<Vec2> pts{pose.position()};
  std::string route_text;
  for (std::size_t i = 0; i < route.size(); ++i) {
    const Node& n = map_.nodes[static_cast<std::size_t>(route[i])];
    route_text += (i ? "," : "") + n.id;
    if (i == 0 && distance(n.pos, pose.position()) < 0.3) continue;  // already standing on it
    pts.push_back(n.pos);
  }
  follower_.setPath(pts);

  job_ = Job{};
  job_.active = true;
  job_.station = station;
  job_.node = st->node;
  job_.action = st->conveyor ? action : TransferAction::None;
  if (follower_.hasPath()) {
    job_.final_heading = follower_.headingAt(follower_.length());
    const double err = wrapAngle(follower_.headingAt(0.0) - pose.theta);
    job_.phase = std::fabs(err) > 30.0 * kPi / 180.0 ? JobPhase::Spin : JobPhase::Drive;
  } else {
    job_.final_heading = pose.theta;
    job_.phase = JobPhase::Settle;
  }
  log(t, "JOB START station=" + std::to_string(station) + " action=" + actionName(job_.action) +
             " route=" + route_text);
  transition(StateEvent::JobStarted, t);
}

void Controller::finishJob(bool ok, double t, const std::string& why) {
  if (ok) ++jobs_completed_;
  else ++jobs_failed_;
  log(t, std::string(ok ? "JOB DONE" : "JOB FAILED") + " station=" + std::to_string(job_.station) +
             (why.empty() ? "" : " " + why));
  job_ = Job{};
  follower_.clear();
  handshake_.reset();
  v_cmd_ = 0.0;
  w_cmd_ = 0.0;
  transition(StateEvent::JobFinished, t);
}

double Controller::navSpeed(const PathStatus& ps) const {
  double v = cfg_.max_speed;
  if (ps.corner_distance < kInf) {
    const double vc = ps.corner_angle > 60.0 * kPi / 180.0 ? cfg_.corner_speed : 0.8;
    v = std::min(v, std::sqrt(vc * vc + 2.0 * cfg_.plan_decel * std::max(0.0, ps.corner_distance - 0.2)));
  }
  if (std::fabs(ps.curvature) > 1e-6) v = std::min(v, std::sqrt(cfg_.lateral_accel / std::fabs(ps.curvature)));
  const double v_goal = std::sqrt(2.0 * cfg_.plan_decel * std::max(0.0, ps.remaining));
  v = std::min(v, std::max(v_goal, ps.remaining > 0.01 ? 0.05 : 0.0));
  if (cfg_.nav_zone_awareness) {
    // Slow down gently before zones, well inside what the safety layer enforces.
    const double front = cfg_.length / 2.0;
    for (double ahead = 0.0; ahead <= 4.0; ahead += 0.1) {
      const double z = map_.speedLimitAt(follower_.pointAt(ps.progress + ahead), cfg_.max_speed);
      if (z >= v) continue;
      v = std::min(v, std::sqrt(z * z + 2.0 * cfg_.plan_decel * std::max(0.0, ahead - front - 0.25)));
    }
  }
  return v;
}

void Controller::runJob(double t, double dt, const PathStatus& ps) {
  const Pose pose = odom_.pose();
  const SafetyConfig& s = cfg_.safety;
  switch (job_.phase) {
    case JobPhase::Spin: {
      const double err = wrapAngle(follower_.headingAt(0.0) - pose.theta);
      v_cmd_ = 0.0;
      if (std::fabs(err) < 0.03 && std::fabs(w_cmd_) < 0.05) {
        w_cmd_ = 0.0;
        job_.phase = JobPhase::Drive;
        break;
      }
      const double target = std::clamp(1.5 * err, -cfg_.spin_rate, cfg_.spin_rate);
      w_cmd_ = rateLimit(w_cmd_, target, cfg_.spin_accel, cfg_.spin_accel, dt);
      break;
    }
    case JobPhase::Drive: {
      if (ps.remaining <= 0.01) {
        v_cmd_ = 0.0;
        w_cmd_ = 0.0;
        job_.phase = JobPhase::Settle;
        job_.settle_since = -1.0;
        break;
      }
      const double target = std::min(navSpeed(ps), decision_.allowed_speed);
      const double decel = decision_.allowed_speed < v_cmd_ ? s.protective_decel : cfg_.accel;
      v_cmd_ = rateLimit(v_cmd_, target, cfg_.accel, decel, dt);
      w_cmd_ = v_cmd_ * ps.curvature;
      if (std::fabs(w_cmd_) > cfg_.max_yaw_rate) {
        w_cmd_ = std::copysign(cfg_.max_yaw_rate, w_cmd_);
        v_cmd_ = cfg_.max_yaw_rate / std::fabs(ps.curvature);
      }
      break;
    }
    case JobPhase::Settle: {
      v_cmd_ = 0.0;
      w_cmd_ = 0.0;
      if (std::fabs(v_meas_) > 0.005) {
        job_.settle_since = -1.0;
        break;
      }
      if (job_.settle_since < 0.0) job_.settle_since = t;
      if (t - job_.settle_since < 0.1) break;
      if (job_.action == TransferAction::None) {
        finishJob(true, t, "");
        break;
      }
      const Vec2 target = map_.nodes[static_cast<std::size_t>(job_.node)].pos;
      const double pos_err = distance(pose.position(), target);
      const double head_err = std::fabs(wrapAngle(pose.theta - job_.final_heading));
      const bool docked = pos_err <= cfg_.dock_position_tol && head_err <= cfg_.dock_heading_tol;
      if (!handshake_.start(job_.station, job_.action, docked, true, t)) {
        diag_.raise(fault::kDockTolerance, t);
        char buf[96];
        std::snprintf(buf, sizeof buf, "(dock error %.3f m, %.1f deg)", pos_err, head_err * 180.0 / kPi);
        finishJob(false, t, buf);
        break;
      }
      diag_.clear(fault::kDockTolerance, t);
      job_.phase = JobPhase::Transfer;
      log(t, std::string("TRANSFER START ") + actionName(job_.action));
      break;
    }
    case JobPhase::Transfer:
    case JobPhase::None:
      v_cmd_ = 0.0;
      w_cmd_ = 0.0;
      break;
  }
}

ControllerOutputs Controller::step(double t, const ControllerInputs& in) {
  const double dt = cfg_.control_period;
  const SafetyConfig& s = cfg_.safety;
  ControllerOutputs out;
  if (boot_t0_ < 0.0) boot_t0_ = t;
  ++cycle_;

  // 1. Inputs and odometry.
  bool wheel_fresh = false;
  WheelFeedback wheel;
  const double scan_t_before = last_scan_t_;
  decodeInputs(t, in, wheel_fresh, wheel);
  const bool imu_ok = t - last_imu_t_ <= s.imu_timeout_s;
  if (wheel_fresh) odom_.update(wheel.left_ticks, wheel.right_ticks, yaw_rate_, imu_ok, dt);

  // 2. Monitors and faults.
  estop_.update(t);
  speed_mon_.update(dt, decision_.allowed_speed, std::fabs(v_meas_), std::fabs(v_cmd_), drive_.brake,
                    t - last_wheel_t_ <= s.feedback_timeout_s);
  updateFaults(t);

  // 3. Boot self-test.
  // Implements: SR-020
  if (sm_.state() == VehicleState::Boot) {
    const bool ok = estop_.everReceived() && have_scan_ && last_wheel_t_ > -kInf && last_imu_t_ > -kInf &&
                    last_hb_t_ > -kInf;
    if (ok) {
      transition(StateEvent::SelfTestPassed, t);
    } else if (t - boot_t0_ >= s.self_test_deadline_s) {
      diag_.raise(fault::kSelfTestFailed, t);
      std::string missing;
      if (!estop_.everReceived()) missing += " estop";
      if (!have_scan_) missing += " scanner";
      if (last_wheel_t_ == -kInf) missing += " drives";
      if (last_imu_t_ == -kInf) missing += " imu";
      if (last_hb_t_ == -kInf) missing += " fleet";
      transition(StateEvent::SelfTestFailed, t, "missing:" + missing);
    }
  }

  // 4. Emergency stop.
  const bool estop_active = estop_.everReceived() && estop_.stopActive();
  if (estop_active && sm_.state() != VehicleState::EStop) {
    if (auto msg = handshake_.abort(t, "e-stop")) out.frames.push_back(msg->encode());
    transition(StateEvent::EStop, t, estop_.discrepancy() ? "(channel discrepancy)" : "");
  } else if (!estop_active && sm_.state() == VehicleState::EStop) {
    transition(StateEvent::EStopReset, t);
  }

  // 5. Fleet commands.
  for (const FleetCommand& c : fleet_cmds_) {
    if (c.cmd == FleetCmd::Dispatch && sm_.state() == VehicleState::Idle) {
      startJob(c.station, c.action, t);
    } else if (c.cmd == FleetCmd::Resume && sm_.state() == VehicleState::Idle && job_.active) {
      transition(StateEvent::Resume, t);
    } else if (c.cmd == FleetCmd::Reset && sm_.state() == VehicleState::Fault) {
      tryFaultReset(t);
    }
  }
  fleet_cmds_.clear();

  // 6. Critical faults stop the vehicle and need a reset.
  const bool critical = diag_.active(fault::kOverspeed) || diag_.active(fault::kDriveTracking) ||
                        diag_.active(fault::kDriveFeedbackLost) || diag_.active(fault::kSelfTestFailed);
  const VehicleState st = sm_.state();
  if (critical && (st == VehicleState::Idle || st == VehicleState::Auto || st == VehicleState::ProtectiveStop)) {
    if (auto msg = handshake_.abort(t, "critical fault")) out.frames.push_back(msg->encode());
    std::string names;
    for (uint16_t code : diag_.activeCodes())
      if (faultInfo(code) && faultInfo(code)->severity == Severity::Critical) names += " " + faultName(code);
    transition(StateEvent::CriticalFault, t, "(" + names.substr(names.empty() ? 0 : 1) + ")");
  }

  // 7. Path geometry for the current job.
  const bool moving_states = sm_.state() == VehicleState::Auto || sm_.state() == VehicleState::ProtectiveStop;
  PathStatus ps;
  if (job_.active && moving_states && job_.phase == JobPhase::Drive) {
    const double lookahead = std::clamp(0.5 + 0.5 * std::fabs(v_meas_), 0.5, 1.2);
    ps = follower_.update(odom_.pose(), lookahead);
  }
  const bool rotating = job_.active && moving_states && job_.phase == JobPhase::Spin;

  // 8. Safety decision.
  SafetyInputs si;
  si.t = t;
  si.scan = have_scan_ ? &scan_points_ : nullptr;
  si.new_scan = last_scan_t_ != scan_t_before;
  si.scan_age = t - last_scan_t_;
  si.heartbeat_age = t - last_hb_t_;
  si.estop_active = estop_active;
  si.overspeed = speed_mon_.overspeed();
  si.critical_fault = critical;
  si.v_meas = std::fabs(v_meas_);
  si.v_cmd = std::fabs(v_cmd_);
  si.pose = odom_.pose();
  si.rotating = rotating;
  const uint16_t prev_reasons = decision_.reasons;
  decision_ = safety_.evaluate(si);
  if (sm_.state() == VehicleState::Auto && decision_.stop == StopKind::Protective) {
    transition(StateEvent::ProtectiveStop, t, "(" + describeReasons(decision_.reasons) + ")");
  } else if (sm_.state() == VehicleState::ProtectiveStop && decision_.stop == StopKind::None) {
    transition(StateEvent::StopCleared, t);
  } else if (sm_.state() == VehicleState::ProtectiveStop && decision_.reasons != prev_reasons) {
    log(t, "HOLD " + describeReasons(decision_.reasons));
  }

  // 9. Motion.
  bool enable = true, brake = false;
  switch (sm_.state()) {
    case VehicleState::Boot:
    case VehicleState::Idle:
      v_cmd_ = 0.0;
      w_cmd_ = 0.0;
      enable = false;
      brake = true;  // parking brake
      break;
    case VehicleState::EStop:
      // Implements: SR-009 (Category 0: drives off, brakes on, this cycle)
      v_cmd_ = 0.0;
      w_cmd_ = 0.0;
      enable = false;
      brake = true;
      break;
    case VehicleState::Fault:
      if (diag_.active(fault::kOverspeed)) {
        // Implements: SR-015 (the drives cannot be trusted: brake now)
        v_cmd_ = 0.0;
        w_cmd_ = 0.0;
        enable = false;
        brake = true;
      } else {
        // Implements: SR-016 (Category 1: controlled stop, then power off)
        v_cmd_ = rateLimit(v_cmd_, 0.0, 0.0, s.protective_decel, dt);
        w_cmd_ = rateLimit(w_cmd_, 0.0, cfg_.spin_accel, cfg_.spin_accel, dt);
        if (v_cmd_ == 0.0 && std::fabs(v_meas_) < 0.02) {
          enable = false;
          brake = true;
        }
      }
      break;
    case VehicleState::ProtectiveStop:
      // Category 2: controlled stop, drives stay powered.
      v_cmd_ = rateLimit(v_cmd_, 0.0, 0.0, s.protective_decel, dt);
      if (job_.phase == JobPhase::Drive) w_cmd_ = v_cmd_ * ps.curvature;
      else w_cmd_ = rateLimit(w_cmd_, 0.0, cfg_.spin_accel, cfg_.spin_accel, dt);
      break;
    case VehicleState::Auto:
      runJob(t, dt, ps);
      break;
  }

  // 10. Conveyor transfer runs in AUTO or during a protective stop.
  // Implements: SR-017 (motion inhibited while the transfer is in progress)
  if (job_.active && job_.phase == JobPhase::Transfer) {
    v_cmd_ = 0.0;
    w_cmd_ = 0.0;
    if (auto msg = handshake_.update(t, in.load_present)) out.frames.push_back(msg->encode());
    if (handshake_.phase() == ConveyorHandshake::Phase::Complete) {
      finishJob(true, t, "transfer complete");
    } else if (handshake_.phase() == ConveyorHandshake::Phase::Failed) {
      if (handshake_.refused()) diag_.raise(fault::kHandshakeRefused, t);
      if (handshake_.timedOut()) diag_.raise(fault::kHandshakeTimeout, t);
      finishJob(false, t, "(" + handshake_.failure() + ")");
    }
  } else if (auto msg = handshake_.update(t, in.load_present)) {
    out.frames.push_back(msg->encode());  // e.g. an ABORT queued by an e-stop
  }

  // 11. Outputs.
  auto [left, right] = diff_.wheelSpeeds(v_cmd_, w_cmd_);
  std::tie(left, right) = DiffDrive::limitWheels(left, right, cfg_.max_wheel_speed);
  drive_.left_mmps = toI16(left * 1000.0);
  drive_.right_mmps = toI16(right * 1000.0);
  drive_.enable = enable;
  drive_.brake = brake;
  // Implements: SR-022 (rolling counter on every drive command)
  drive_.counter = drive_counter_++;
  out.frames.push_back(drive_.encode());

  SafetyStateMsg ssm;
  ssm.vehicle_state = static_cast<uint8_t>(sm_.state());
  ssm.stop_category = stopCategory(decision_.stop);
  ssm.reasons = decision_.reasons;
  ssm.field_band = static_cast<uint8_t>(decision_.band);
  ssm.allowed_mmps = static_cast<uint16_t>(std::clamp(decision_.allowed_speed * 1000.0, 0.0, 65535.0));
  out.frames.push_back(ssm.encode());

  if (cycle_ % 5 == 0) {
    const Pose p = odom_.pose();
    VehicleStatusMsg vs;
    vs.state = static_cast<uint8_t>(sm_.state());
    vs.x_cm = toI16(p.x * 100.0);
    vs.y_cm = toI16(p.y * 100.0);
    vs.heading_mrad = toI16(p.theta * 1000.0);
    vs.jobs_finished = static_cast<uint8_t>((jobs_completed_ + jobs_failed_) & 0xFF);
    out.frames.push_back(vs.encode());
    out.frames.push_back(Heartbeat{canid::kVehicleHeartbeat, hb_counter_++}.encode());
  }
  for (const DiagFrame& d : diag_.takeChanges()) {
    out.frames.push_back(d.encode());
    log(t, std::string("FAULT ") + (d.active ? "RAISED " : "CLEARED ") + faultName(d.code));
  }
  out.rollers_on = handshake_.rollersOn();
  return out;
}

}  // namespace tug
