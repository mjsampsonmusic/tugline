#include "tugline/safety.h"

#include <algorithm>
#include <cmath>
#include <string>

namespace tug {

double VehicleConfig::sweepRadius() const { return std::hypot(length / 2.0, width / 2.0); }

uint8_t stopCategory(StopKind k) {
  switch (k) {
    case StopKind::Emergency: return 0;
    case StopKind::FaultStop: return 1;
    case StopKind::Protective: return 2;
    default: return 3;
  }
}

const char* stopKindName(StopKind k) {
  switch (k) {
    case StopKind::Emergency: return "EMERGENCY";
    case StopKind::FaultStop: return "FAULT_STOP";
    case StopKind::Protective: return "PROTECTIVE";
    default: return "NONE";
  }
}

std::string describeReasons(uint16_t r) {
  static const std::pair<uint16_t, const char*> names[] = {
      {reason::kFieldProtective, "FIELD_PROTECTIVE"}, {reason::kFieldWarning, "FIELD_WARNING"},
      {reason::kZoneLimit, "ZONE_LIMIT"},             {reason::kNoEntry, "NO_ENTRY"},
      {reason::kEStop, "ESTOP"},                      {reason::kScanStale, "SCAN_STALE"},
      {reason::kCommsLost, "COMMS_LOST"},             {reason::kOverspeed, "OVERSPEED"},
      {reason::kFault, "FAULT"},                      {reason::kRotationBlocked, "ROTATION_BLOCKED"},
      {reason::kResumeHold, "RESUME_HOLD"}};
  std::string out;
  for (const auto& [bit, name] : names) {
    if (r & bit) {
      if (!out.empty()) out += '|';
      out += name;
    }
  }
  return out.empty() ? "-" : out;
}

// ---------------------------------------------------------------- fields

double FieldSet::stoppingDistance(double v, double reaction_time, double decel) {
  v = std::max(v, 0.0);
  return v * reaction_time + v * v / (2.0 * decel);
}

// Implements: SR-002
FieldSet::FieldSet(const VehicleConfig& cfg) {
  const SafetyConfig& s = cfg.safety;
  front_ = cfg.length / 2.0;
  half_width_ = cfg.width / 2.0 + s.side_margin_m;
  for (double v : s.band_speeds) {
    FieldBand b;
    b.v_top = v;
    b.protective_length =
        std::max(s.min_field_length_m, stoppingDistance(v, s.reaction_time_s, s.protective_decel) + s.field_margin_m);
    b.warning_length = b.protective_length + s.warning_extra_m;
    bands_.push_back(b);
  }
}

int FieldSet::bandFor(double speed) const {
  for (std::size_t i = 0; i < bands_.size(); ++i)
    if (speed <= bands_[i].v_top + 1e-9) return static_cast<int>(i);
  return static_cast<int>(bands_.size()) - 1;
}

bool FieldSet::inBox(double length, Vec2 p) const {
  return p.x >= front_ && p.x <= front_ + length && std::fabs(p.y) <= half_width_;
}

bool FieldSet::inProtective(int band, Vec2 p) const {
  return inBox(bands_[static_cast<std::size_t>(band)].protective_length, p);
}

bool FieldSet::inWarning(int band, Vec2 p) const {
  return inBox(bands_[static_cast<std::size_t>(band)].warning_length, p);
}

// ---------------------------------------------------------------- detection

// Implements: SR-001, SR-005
Detection ObstacleDetector::evaluate(const std::vector<Vec2>& points, const FieldSet& fields) const {
  Detection det;
  const std::size_t nb = fields.bands().size();
  det.protective_hit.assign(nb, false);
  det.warning_hit.assign(nb, false);
  if (points.empty()) return det;

  // Group consecutive returns into clusters. A cluster is an object.
  std::vector<std::vector<std::size_t>> clusters;
  clusters.push_back({0});
  for (std::size_t i = 1; i < points.size(); ++i) {
    if (distance(points[i], points[i - 1]) > cfg_.cluster_gap_m) clusters.push_back({});
    clusters.back().push_back(i);
  }
  // The scan is a full circle, so the last cluster may continue into the first.
  if (clusters.size() > 1 && distance(points.back(), points.front()) <= cfg_.cluster_gap_m) {
    auto& last = clusters.back();
    clusters.front().insert(clusters.front().end(), last.begin(), last.end());
    clusters.pop_back();
  }

  for (const auto& c : clusters) {
    if (static_cast<int>(c.size()) < cfg_.min_cluster_points) {
      det.noise_points += static_cast<int>(c.size());
      continue;
    }
    ++det.clusters;
    for (std::size_t idx : c) {
      const Vec2 p = points[idx];
      det.nearest_any = std::min(det.nearest_any, norm(p));
      if (p.x >= fields.front() && std::fabs(p.y) <= fields.halfWidth())
        det.nearest_ahead = std::min(det.nearest_ahead, p.x - fields.front());
      for (std::size_t b = 0; b < nb; ++b) {
        if (fields.inProtective(static_cast<int>(b), p)) det.protective_hit[b] = true;
        if (fields.inWarning(static_cast<int>(b), p)) det.warning_hit[b] = true;
      }
    }
  }
  return det;
}

// Implements: SR-005
Detection ObstacleDetector::confirm(const Detection& older, const Detection& newer) {
  Detection d = newer;
  for (std::size_t b = 0; b < d.protective_hit.size() && b < older.protective_hit.size(); ++b) {
    d.protective_hit[b] = older.protective_hit[b] && newer.protective_hit[b];
    d.warning_hit[b] = older.warning_hit[b] && newer.warning_hit[b];
  }
  d.nearest_ahead = std::max(older.nearest_ahead, newer.nearest_ahead);
  d.nearest_any = std::max(older.nearest_any, newer.nearest_any);
  return d;
}

// ---------------------------------------------------------------- e-stop

void EStopMonitor::onFrame(const EStopStatus& status, double t) {
  status_ = status;
  if (status.reset_pressed && !prev_reset_) reset_edge_ = true;
  prev_reset_ = status.reset_pressed;
  last_frame_t_ = t;
}

// Implements: SR-009, SR-010, SR-011, SR-012
void EStopMonitor::update(double t) {
  if (last_frame_t_ < 0.0) {
    // Nothing heard yet. Hold the vehicle but do not latch: the boot
    // self-test reports a missing e-stop circuit separately.
    pressed_ = true;
    lost_ = false;
    reset_edge_ = false;
    return;
  }
  lost_ = (t - last_frame_t_) > cfg_.estop_signal_timeout_s;
  const bool ch1 = status_.ch1_closed && !lost_;
  const bool ch2 = status_.ch2_closed && !lost_;

  if (!lost_ && status_.ch1_closed != status_.ch2_closed) {
    if (discrepancy_since_ < 0.0) discrepancy_since_ = t;
    if (t - discrepancy_since_ >= cfg_.estop_discrepancy_s - 1e-9) {
      discrepancy_ = true;
      need_both_open_ = true;
    }
  } else {
    discrepancy_since_ = -1.0;
  }
  if (!lost_ && !status_.ch1_closed && !status_.ch2_closed) need_both_open_ = false;

  pressed_ = !ch1 || !ch2;
  if (pressed_) latched_ = true;

  if (reset_edge_) {
    reset_edge_ = false;
    if (latched_ && !pressed_ && !need_both_open_) {
      latched_ = false;
      discrepancy_ = false;
    }
  }
}

// ---------------------------------------------------------------- speed

// Implements: SR-015, SR-016
void SpeedMonitor::update(double dt, double allowed, double v_meas, double v_cmd, bool braking,
                          bool feedback_valid) {
  if (!feedback_valid) {
    // No current speed reading. Keep the envelope moving but judge nothing;
    // the stale-feedback fault (SR-021) covers this case.
    if (initialized_) envelope_ = std::max(allowed, envelope_ - cfg_.protective_decel * dt);
    return;
  }
  if (!initialized_) {
    envelope_ = allowed;
    initialized_ = true;
  }
  // The envelope may only fall as fast as a protective stop decelerates.
  envelope_ = std::max(allowed, envelope_ - cfg_.protective_decel * dt);
  if (v_meas > envelope_ + cfg_.overspeed_tolerance) {
    over_time_ += dt;
    if (over_time_ >= cfg_.overspeed_time_s - 1e-9) overspeed_ = true;
  } else {
    over_time_ = 0.0;
  }
  if (!braking && std::fabs(v_meas - v_cmd) > cfg_.tracking_error_limit) {
    track_time_ += dt;
    if (track_time_ >= cfg_.tracking_error_time_s - 1e-9) tracking_ = true;
  } else {
    track_time_ = 0.0;
  }
}

void SpeedMonitor::reset() {
  overspeed_ = false;
  tracking_ = false;
  over_time_ = 0.0;
  track_time_ = 0.0;
  initialized_ = false;
}

// ---------------------------------------------------------------- monitor

SafetyMonitor::SafetyMonitor(const VehicleConfig& cfg, const MapData& map)
    : cfg_(cfg), map_(map), fields_(cfg), detector_(cfg.safety) {}

// Implements: SR-007, SR-008
double SafetyMonitor::zoneEnvelope(const Pose& pose, bool& no_entry_close) const {
  const SafetyConfig& s = cfg_.safety;
  const double vmax = s.band_speeds.back();
  double allowed = std::min(map_.speedLimitAt(pose.position(), vmax),
                            map_.speedLimitAt(toWorld(pose, {fields_.front(), 0.0}), vmax));
  no_entry_close = map_.inNoEntry(pose.position()) || map_.inNoEntry(toWorld(pose, {fields_.front(), 0.0}));
  // Distance used up by reaction time and margin before braking starts.
  const double d0 = vmax * s.reaction_time_s + s.field_margin_m;
  const double horizon = fields_.bands().back().protective_length + 0.5;
  for (double ahead = 0.05; ahead <= horizon + 1e-9; ahead += 0.05) {
    const Vec2 p = toWorld(pose, {fields_.front() + ahead, 0.0});
    const double z = map_.speedLimitAt(p, vmax);
    if (z >= allowed) continue;
    if (map_.inNoEntry(p) && ahead <= d0 + 0.05) no_entry_close = true;
    const double brake = std::max(0.0, ahead - d0);
    allowed = std::min(allowed, std::sqrt(z * z + 2.0 * s.protective_decel * brake));
  }
  return allowed;
}

SafetyDecision SafetyMonitor::evaluate(const SafetyInputs& in) {
  const SafetyConfig& s = cfg_.safety;
  SafetyDecision d;
  d.allowed_speed = s.band_speeds.back();
  uint16_t protective = 0;

  if (in.estop_active) {
    d.stop = StopKind::Emergency;
    d.reasons |= reason::kEStop;
  }
  if (in.overspeed) {
    d.stop = StopKind::Emergency;
    d.reasons |= reason::kOverspeed;
  }
  if (in.critical_fault) {
    if (d.stop != StopKind::Emergency) d.stop = StopKind::FaultStop;
    d.reasons |= reason::kFault;
  }

  // Implements: SR-013
  if (in.scan_age > s.scan_timeout_s) protective |= reason::kScanStale;
  // Implements: SR-014
  if (in.heartbeat_age > s.heartbeat_timeout_s) protective |= reason::kCommsLost;

  const double v_ref = std::max(in.v_meas, in.v_cmd);
  d.band = fields_.bandFor(v_ref);
  if (in.scan && (in.new_scan || !have_detection_)) {
    const Detection raw = detector_.evaluate(*in.scan, fields_);
    confirmed_ = have_detection_ ? ObstacleDetector::confirm(last_raw_, raw) : raw;
    last_raw_ = raw;
    have_detection_ = true;
  }
  if (in.scan) {
    const Detection& det = confirmed_;
    d.nearest_ahead = det.nearest_ahead;
    d.nearest_any = det.nearest_any;
    // Implements: SR-001 (forward fields apply whenever the vehicle may drive)
    if (!in.rotating && det.protective_hit[static_cast<std::size_t>(d.band)]) protective |= reason::kFieldProtective;
    // Implements: SR-003 (fastest band whose protective field is clear)
    int clear = -1;
    for (std::size_t b = 0; b < det.protective_hit.size(); ++b) {
      if (det.protective_hit[b]) break;
      clear = static_cast<int>(b);
    }
    d.allowed_speed = clear >= 0 ? fields_.bands()[static_cast<std::size_t>(clear)].v_top : 0.0;
    // Implements: SR-004
    if (det.warning_hit[static_cast<std::size_t>(d.band)]) {
      d.allowed_speed = std::min(d.allowed_speed, s.slow_speed);
      d.reasons |= reason::kFieldWarning;
    }
    // Implements: SR-019
    if (in.rotating && det.nearest_any < cfg_.sweepRadius() + s.rotation_margin_m) protective |= reason::kRotationBlocked;
  } else {
    d.allowed_speed = 0.0;
  }

  bool no_entry_close = false;
  d.zone_limit = zoneEnvelope(in.pose, no_entry_close);
  if (d.zone_limit < d.allowed_speed) {
    d.allowed_speed = d.zone_limit;
    d.reasons |= reason::kZoneLimit;
  }
  if (no_entry_close) protective |= reason::kNoEntry;

  // Implements: SR-006
  if (protective != 0) {
    last_protective_t_ = in.t;
  } else if (in.t - last_protective_t_ < s.resume_clear_time_s) {
    protective |= reason::kResumeHold;
  }
  d.reasons |= protective;
  if (protective != 0 && d.stop == StopKind::None) d.stop = StopKind::Protective;
  if (d.stop != StopKind::None) d.allowed_speed = 0.0;
  return d;
}

}  // namespace tug
