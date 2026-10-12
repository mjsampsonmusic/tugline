#include "scenario.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include "plant.h"
#include "tugline/candump.h"
#include "tugline/controller.h"
#include "tugline/diagnostics.h"
#include "tugline/state_machine.h"

namespace tug::sim {

namespace {

[[noreturn]] void fail(int line, const std::string& msg) {
  throw std::runtime_error("scenario line " + std::to_string(line) + ": " + msg);
}

double num(const std::string& s, int line) {
  try {
    std::size_t used = 0;
    const double v = std::stod(s, &used);
    if (used != s.size()) fail(line, "bad number " + s);
    return v;
  } catch (const std::invalid_argument&) {
    fail(line, "bad number " + s);
  }
}

std::string joinPath(const std::string& dir, const std::string& rel) {
  if (rel.empty() || rel[0] == '/' || dir.empty()) return rel;
  return dir + "/" + rel;
}

const std::set<std::string> kEventTypes = {
    "estop_press", "estop_release", "estop_reset", "estop_ch1", "heartbeat_loss", "scan_corrupt",
    "remove_box",  "fleet_resume",  "fleet_reset", "motor_gain", "feedback_loss", "imu_loss"};

const std::set<std::string> kExpectTypes = {
    "no_collision",   "min_clearance",     "jobs_completed",   "jobs_failed",   "final_state",
    "state_visited",  "state_not_visited", "fault_raised",     "fault_not_raised", "zone_speed_ok",
    "stopped_by",     "max_speed_between", "moving_at", "zone_not_entered"};

}  // namespace

ScenarioSpec parseScenario(const std::string& text, const std::string& base_dir) {
  ScenarioSpec s;
  std::istringstream lines(text);
  std::string raw;
  int ln = 0;
  while (std::getline(lines, raw)) {
    ++ln;
    const auto hash = raw.find('#');
    if (hash != std::string::npos) raw.erase(hash);
    std::istringstream in(raw);
    std::vector<std::string> tok;
    for (std::string w; in >> w;) tok.push_back(w);
    if (tok.empty()) continue;
    const std::string& k = tok[0];
    auto need = [&](std::size_t n) {
      if (tok.size() < n + 1) fail(ln, k + " needs " + std::to_string(n) + " values");
    };
    if (k == "name") {
      need(1);
      s.name = tok[1];
    } else if (k == "description") {
      for (std::size_t i = 1; i < tok.size(); ++i) s.description += (i > 1 ? " " : "") + tok[i];
    } else if (k == "map") {
      need(1);
      s.map_path = joinPath(base_dir, tok[1]);
    } else if (k == "duration") {
      need(1);
      s.duration = num(tok[1], ln);
    } else if (k == "start") {
      need(2);
      s.start_node = tok[1];
      s.start_heading_deg = num(tok[2], ln);
    } else if (k == "job") {
      need(2);
      JobSpec j;
      j.station = static_cast<int>(num(tok[1], ln));
      if (tok[2] == "load") j.action = TransferAction::Load;
      else if (tok[2] == "unload") j.action = TransferAction::Unload;
      else if (tok[2] == "none") j.action = TransferAction::None;
      else fail(ln, "job action must be load, unload, or none");
      s.jobs.push_back(j);
    } else if (k == "pedestrian") {
      need(7);
      Pedestrian p;
      p.name = tok[1];
      p.from = {num(tok[2], ln), num(tok[3], ln)};
      p.to = {num(tok[4], ln), num(tok[5], ln)};
      p.speed = num(tok[6], ln);
      p.start_time = num(tok[7], ln);
      if (p.speed <= 0.0) fail(ln, "pedestrian speed must be positive");
      s.pedestrians.push_back(p);
    } else if (k == "box") {
      need(5);
      Rect r{num(tok[2], ln), num(tok[3], ln), num(tok[4], ln), num(tok[5], ln)};
      if (r.x1 <= r.x0 || r.y1 <= r.y0) fail(ln, "box must have x1 > x0 and y1 > y0");
      s.boxes.push_back({tok[1], r});
    } else if (k == "event") {
      need(2);
      ScenarioEvent e;
      e.t = num(tok[1], ln);
      e.type = tok[2];
      if (!kEventTypes.count(e.type)) fail(ln, "unknown event " + e.type);
      e.args.assign(tok.begin() + 3, tok.end());
      s.events.push_back(e);
    } else if (k == "expect") {
      need(1);
      Expectation x;
      x.type = tok[1];
      if (!kExpectTypes.count(x.type)) fail(ln, "unknown expectation " + x.type);
      x.args.assign(tok.begin() + 2, tok.end());
      x.line = ln;
      s.expects.push_back(x);
    } else if (k == "covers") {
      s.covers.insert(s.covers.end(), tok.begin() + 1, tok.end());
    } else if (k == "option") {
      need(1);
      const std::string& o = tok[1];
      if (o == "silent_station") {
        need(2);
        s.silent_stations.insert(static_cast<int>(num(tok[2], ln)));
      } else if (o == "nav_zone_awareness") {
        need(2);
        s.nav_zone_awareness = tok[2] != "off";
      } else if (o == "dust") {
        need(2);
        s.dust = num(tok[2], ln);
      } else if (o == "seed") {
        need(2);
        s.seed = static_cast<uint32_t>(num(tok[2], ln));
      } else if (o == "disconnect") {
        need(2);
        s.disconnected.insert(tok[2]);
      } else {
        fail(ln, "unknown option " + o);
      }
    } else {
      fail(ln, "unknown keyword " + k);
    }
  }
  if (s.name.empty()) fail(ln, "scenario needs a name");
  if (s.map_path.empty()) fail(ln, "scenario needs a map");
  if (s.start_node.empty()) fail(ln, "scenario needs a start node");
  std::stable_sort(s.events.begin(), s.events.end(),
                   [](const ScenarioEvent& a, const ScenarioEvent& b) { return a.t < b.t; });
  return s;
}

ScenarioSpec loadScenarioFile(const std::string& path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot open scenario " + path);
  std::stringstream ss;
  ss << f.rdbuf();
  const auto slash = path.find_last_of('/');
  return parseScenario(ss.str(), slash == std::string::npos ? "." : path.substr(0, slash));
}

namespace {

// The conveyor PLC at one station.
struct PlcSim {
  uint8_t station = 0;
  bool silent = false;
  uint8_t seq = 0;
  AgvReq direction = AgvReq::None;
  double transfer_at = -1.0;

  void onFrame(const AgvToPlc& m, double t, std::vector<std::pair<double, CanFrame>>& outbox) {
    if (silent || m.station != station) return;
    switch (m.req) {
      case AgvReq::RequestLoad:
      case AgvReq::RequestUnload:
        seq = m.seq;
        direction = m.req;
        outbox.push_back({t + 0.3, PlcToAgv{station, PlcCmd::Ready, seq}.encode()});
        break;
      case AgvReq::RollersRunning:
        if (m.seq != seq) break;
        outbox.push_back({t + 0.2, PlcToAgv{station, PlcCmd::ConveyorRunning, seq}.encode()});
        transfer_at = t + 2.2;
        break;
      case AgvReq::TransferDone:
        if (m.seq != seq) break;
        outbox.push_back({t + 0.2, PlcToAgv{station, PlcCmd::AckDone, seq}.encode()});
        transfer_at = -1.0;
        break;
      case AgvReq::Abort:
        transfer_at = -1.0;
        break;
      default:
        break;
    }
  }

  void update(double t, bool rollers_on, bool& load_present) {
    if (transfer_at >= 0.0 && t >= transfer_at && rollers_on) {
      load_present = direction == AgvReq::RequestLoad;
      transfer_at = -1.0;
    }
  }
};

// The fleet manager: sends one job at a time, waits for the vehicle to
// report it finished, and forwards scripted RESUME and RESET commands.
struct FleetSim {
  std::vector<JobSpec> jobs;
  std::size_t next = 0;
  int dispatched = 0;
  double last_dispatch_t = -1e9;
  bool status_seen = false;
  uint8_t vehicle_state = 0;
  uint8_t vehicle_finished = 0;

  void onStatus(const VehicleStatusMsg& m) {
    status_seen = true;
    vehicle_state = m.state;
    vehicle_finished = m.jobs_finished;
  }

  void update(double t, std::vector<std::pair<double, CanFrame>>& outbox) {
    if (!status_seen || next >= jobs.size()) return;
    if (vehicle_state != static_cast<uint8_t>(VehicleState::Idle)) return;
    if (vehicle_finished != static_cast<uint8_t>(dispatched & 0xFF)) return;
    if (t - last_dispatch_t < 1.0) return;
    const JobSpec& j = jobs[next++];
    outbox.push_back({t, FleetCommand{FleetCmd::Dispatch, static_cast<uint8_t>(j.station), j.action}.encode()});
    ++dispatched;
    last_dispatch_t = t;
  }
};

struct Window {
  double from = -1.0, to = -1.0;
  bool contains(double t) const { return t >= from && t < to; }
};

}  // namespace

RunResult runScenario(const ScenarioSpec& spec, const RunSinks& sinks) {
  RunResult res;
  const MapData map = loadMapFile(spec.map_path);
  World world(map);
  for (const auto& [name, rect] : spec.boxes) world.addBox(name, rect);
  for (const Pedestrian& p : spec.pedestrians) world.addPedestrian(p);

  VehicleConfig cfg;
  cfg.nav_zone_awareness = spec.nav_zone_awareness;
  const int start_idx = map.nodeIndex(spec.start_node);
  if (start_idx < 0) throw std::runtime_error("unknown start node " + spec.start_node);
  const Vec2 sp = map.nodes[static_cast<std::size_t>(start_idx)].pos;
  const Pose start{sp.x, sp.y, wrapAngle(spec.start_heading_deg * kPi / 180.0)};

  Controller ctl(cfg, map);
  ctl.setInitialPose(start);
  Plant plant(PlantConfig{}, start);
  Rng rng(spec.seed);

  std::vector<PlcSim> plcs;
  for (const Station& st : map.stations) {
    if (!st.conveyor) continue;
    PlcSim p;
    p.station = static_cast<uint8_t>(st.number);
    p.silent = spec.silent_stations.count(st.number) > 0;
    plcs.push_back(p);
  }
  FleetSim fleet;
  fleet.jobs = spec.jobs;

  bool ch1 = true, ch2 = true;
  double reset_until = -1.0;
  Window hb_loss, scan_corrupt, feedback_loss, imu_loss;
  std::size_t next_event = 0;
  std::vector<std::pair<double, CanFrame>> outbox;  // (deliver at, frame) to the controller
  bool load_present = false;
  uint8_t estop_ctr = 0, fleet_hb_ctr = 0;
  uint16_t scan_seq = 0;
  const auto has = [&](const char* dev) { return spec.disconnected.count(dev) == 0; };

  if (sinks.telemetry) {
    *sinks.telemetry << "t,x,y,theta,est_x,est_y,est_theta,v_true,v_meas,v_cmd,w_cmd,state,job_phase,allowed,"
                        "band,stop,reasons,zone,clearance,nearest,rollers,load\n";
  }

  const double dt = cfg.control_period;
  const int steps = static_cast<int>(std::lround(spec.duration / dt));
  Vec2 last_pos = start.position();
  for (int k = 0; k <= steps; ++k) {
    const double t = k * dt;

    // Scripted events.
    while (next_event < spec.events.size() && spec.events[next_event].t <= t + 1e-9) {
      const ScenarioEvent& e = spec.events[next_event++];
      const auto arg = [&](std::size_t i) { return i < e.args.size() ? std::stod(e.args[i]) : 0.0; };
      if (e.type == "estop_press") ch1 = ch2 = false;
      else if (e.type == "estop_release") ch1 = ch2 = true;
      else if (e.type == "estop_reset") reset_until = t + 0.1;
      else if (e.type == "estop_ch1") ch1 = !e.args.empty() && e.args[0] == "closed";
      else if (e.type == "heartbeat_loss") hb_loss = {t, t + arg(0)};
      else if (e.type == "scan_corrupt") scan_corrupt = {t, t + arg(0)};
      else if (e.type == "feedback_loss") feedback_loss = {t, t + arg(0)};
      else if (e.type == "imu_loss") imu_loss = {t, t + arg(0)};
      else if (e.type == "remove_box") world.removeBox(e.args.empty() ? "" : e.args[0]);
      else if (e.type == "motor_gain") plant.setGain(arg(0));
      else if (e.type == "fleet_resume") outbox.push_back({t, FleetCommand{FleetCmd::Resume, 0, TransferAction::None}.encode()});
      else if (e.type == "fleet_reset") outbox.push_back({t, FleetCommand{FleetCmd::Reset, 0, TransferAction::None}.encode()});
    }

    // Build this cycle's inputs.
    ControllerInputs in;
    std::vector<std::pair<double, CanFrame>> later;
    for (auto& [when, f] : outbox) {
      if (when <= t + 1e-9) in.frames.push_back(f);
      else later.push_back({when, f});
    }
    outbox.swap(later);
    if (has("estop")) in.frames.push_back(EStopStatus{ch1, ch2, t < reset_until, estop_ctr++}.encode());
    const WheelFeedback fb = plant.takeFeedback(rng);
    if (has("drives") && !feedback_loss.contains(t)) in.frames.push_back(fb.encode());
    const ImuData imu = plant.imu(rng);
    if (has("imu") && !imu_loss.contains(t)) in.frames.push_back(imu.encode());
    if (has("fleet") && k % 5 == 0 && !hb_loss.contains(t))
      in.frames.push_back(Heartbeat{canid::kFleetHeartbeat, fleet_hb_ctr++}.encode());
    if (has("scanner") && k % 2 == 0) {
      ScanFrame scan;
      scan.seq = scan_seq++;
      const ScanGeometry geo;
      scan.angle_min_cdeg = static_cast<int16_t>(geo.angle_min_deg * 100);
      scan.angle_inc_cdeg = static_cast<uint16_t>(geo.angle_inc_deg * 100);
      scan.ranges_mm = world.scan(plant.pose(), t, rng, spec.dust, geo);
      in.serial = encodeScanFrame(scan);
      if (scan_corrupt.contains(t)) in.serial[in.serial.size() / 2] ^= 0x5A;
    }
    in.load_present = load_present;

    // Run the onboard software for one cycle.
    const ControllerOutputs out = ctl.step(t, in);

    if (sinks.canlog) {
      for (const CanFrame& f : in.frames) *sinks.canlog << formatCandump(t, f) << '\n';
      for (const CanFrame& f : out.frames) *sinks.canlog << formatCandump(t, f) << '\n';
    }
    for (const std::string& line : ctl.takeEvents())
      if (sinks.events) *sinks.events << line << '\n';

    // Deliver outputs to the plant, the PLCs, and the fleet manager.
    for (const CanFrame& f : out.frames) {
      if (f.id == canid::kDriveCommand) {
        plant.receive(f, t);
      } else if (f.id == canid::kAgvToPlc) {
        if (auto m = AgvToPlc::decode(f))
          for (PlcSim& p : plcs) p.onFrame(*m, t, outbox);
      } else if (f.id == canid::kVehicleStatus) {
        if (auto m = VehicleStatusMsg::decode(f)) fleet.onStatus(*m);
      }
    }
    for (PlcSim& p : plcs) p.update(t, out.rollers_on, load_present);
    if (has("fleet")) fleet.update(t, outbox);

    // Physics for one control period.
    for (int sub = 0; sub < 4; ++sub) plant.step(dt / 4.0, t + sub * dt / 4.0);

    // Measurements for the verdict (these use true positions, not the controller's estimate).
    const Pose truth = plant.pose();
    const double v_true = std::fabs(plant.speed());
    res.distance_m += distance(last_pos, truth.position());
    last_pos = truth.position();
    res.max_speed = std::max(res.max_speed, v_true);
    res.speed_trace.push_back({t + dt, v_true});
    std::string nearest;
    const double clr = world.clearance(truth, cfg.length, cfg.width, t + dt, nearest);
    if (clr < res.min_clearance) {
      res.min_clearance = clr;
      res.nearest_object = nearest;
      res.min_clearance_time = t + dt;
    }
    if (clr <= 0.0) res.collision = true;
    const std::vector<Vec2> corners = footprintCorners(truth, cfg.length, cfg.width);
    for (const Zone& z : map.zones) {
      if (z.rect.contains(truth.position())) {
        double& m = res.zone_max_speed[z.name];
        m = std::max(m, v_true);
      }
      for (const Vec2& c : corners)
        if (z.rect.contains(c)) res.zones_touched.insert(z.name);
    }
    res.states_visited.insert(stateName(ctl.state()));

    if (sinks.telemetry) {
      const Pose est = ctl.estimatedPose();
      const SafetyDecision& d = ctl.safety();
      char row[512];
      std::snprintf(row, sizeof row,
                    "%.2f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%s,%s,%.3f,%d,%s,%u,%s,%.3f,%s,%d,%d\n",
                    t, truth.x, truth.y, truth.theta, est.x, est.y, est.theta, v_true, ctl.vMeas(), ctl.vCmd(),
                    ctl.wCmd(), stateName(ctl.state()), jobPhaseName(ctl.jobPhase()), d.allowed_speed, d.band,
                    stopKindName(d.stop), d.reasons, map.zoneNameAt(truth.position()).c_str(),
                    std::min(clr, 99.0), nearest.c_str(), out.rollers_on ? 1 : 0, load_present ? 1 : 0);
      *sinks.telemetry << row;
    }
  }

  res.jobs_completed = ctl.jobsCompleted();
  res.jobs_failed = ctl.jobsFailed();
  res.final_state = stateName(ctl.state());
  for (const auto& [code, rec] : ctl.diagnostics().records())
    if (rec.count > 0) res.faults_raised.insert(faultName(code));

  // Check expectations.
  auto failf = [&](const Expectation& x, const std::string& msg) {
    res.failures.push_back("line " + std::to_string(x.line) + " expect " + x.type + ": " + msg);
  };
  auto speedAt = [&](double when) {
    for (const auto& [ts, v] : res.speed_trace)
      if (ts >= when - 1e-9) return v;
    return res.speed_trace.empty() ? 0.0 : res.speed_trace.back().second;
  };
  for (const Expectation& x : spec.expects) {
    const auto a = [&](std::size_t i) -> const std::string& {
      static const std::string empty;
      return i < x.args.size() ? x.args[i] : empty;
    };
    char buf[160];
    if (x.type == "no_collision") {
      if (res.collision) failf(x, "collided with " + res.nearest_object);
    } else if (x.type == "min_clearance") {
      const double want = std::stod(a(0));
      if (res.min_clearance < want) {
        std::snprintf(buf, sizeof buf, "got %.3f m to %s at t=%.2f, want >= %.3f", res.min_clearance,
                      res.nearest_object.c_str(), res.min_clearance_time, want);
        failf(x, buf);
      }
    } else if (x.type == "jobs_completed") {
      if (res.jobs_completed != std::stoi(a(0))) failf(x, "got " + std::to_string(res.jobs_completed));
    } else if (x.type == "jobs_failed") {
      if (res.jobs_failed != std::stoi(a(0))) failf(x, "got " + std::to_string(res.jobs_failed));
    } else if (x.type == "final_state") {
      if (res.final_state != a(0)) failf(x, "got " + res.final_state);
    } else if (x.type == "state_visited") {
      if (!res.states_visited.count(a(0))) failf(x, a(0) + " never entered");
    } else if (x.type == "state_not_visited") {
      if (res.states_visited.count(a(0))) failf(x, a(0) + " was entered");
    } else if (x.type == "fault_raised") {
      if (!res.faults_raised.count(a(0))) failf(x, a(0) + " never raised");
    } else if (x.type == "fault_not_raised") {
      if (res.faults_raised.count(a(0))) failf(x, a(0) + " was raised");
    } else if (x.type == "zone_speed_ok") {
      const double tol = x.args.size() > 1 ? std::stod(a(1)) : 0.05;
      double limit = -1.0;
      for (const Zone& z : map.zones)
        if (z.name == a(0)) limit = z.speed_limit;
      if (limit < 0.0) {
        failf(x, "no zone named " + a(0));
      } else if (!res.zone_max_speed.count(a(0))) {
        failf(x, "vehicle never entered " + a(0));
      } else if (res.zone_max_speed[a(0)] > limit + tol) {
        std::snprintf(buf, sizeof buf, "max %.3f m/s in a %.2f m/s zone", res.zone_max_speed[a(0)], limit);
        failf(x, buf);
      }
    } else if (x.type == "stopped_by") {
      const double when = std::stod(a(0));
      if (speedAt(when) > 0.01) {
        std::snprintf(buf, sizeof buf, "still moving at %.3f m/s at t=%.2f", speedAt(when), when);
        failf(x, buf);
      }
    } else if (x.type == "moving_at") {
      const double when = std::stod(a(0));
      if (speedAt(when) < 0.05) {
        std::snprintf(buf, sizeof buf, "standing still at t=%.2f", when);
        failf(x, buf);
      }
    } else if (x.type == "zone_not_entered") {
      if (res.zones_touched.count(a(0))) failf(x, "vehicle footprint entered " + a(0));
    } else if (x.type == "max_speed_between") {
      const double t0 = std::stod(a(0)), t1 = std::stod(a(1)), vmax = std::stod(a(2));
      for (const auto& [ts, v] : res.speed_trace) {
        if (ts >= t0 && ts <= t1 && v > vmax) {
          std::snprintf(buf, sizeof buf, "%.3f m/s at t=%.2f, limit %.3f", v, ts, vmax);
          failf(x, buf);
          break;
        }
      }
    }
  }
  res.passed = res.failures.empty();
  return res;
}

std::string formatSummary(const ScenarioSpec& spec, const RunResult& r) {
  std::ostringstream o;
  char buf[256];
  o << (r.passed ? "PASS " : "FAIL ") << spec.name << '\n';
  std::snprintf(buf, sizeof buf,
                "  jobs %d done / %d failed, final state %s, distance %.1f m, top speed %.2f m/s\n",
                r.jobs_completed, r.jobs_failed, r.final_state.c_str(), r.distance_m, r.max_speed);
  o << buf;
  std::snprintf(buf, sizeof buf, "  closest approach %.3f m to %s at t=%.2f s%s\n", r.min_clearance,
                r.nearest_object.c_str(), r.min_clearance_time, r.collision ? "  ** COLLISION **" : "");
  o << buf;
  o << "  states:";
  for (const auto& s : r.states_visited) o << ' ' << s;
  o << "\n  faults:";
  if (r.faults_raised.empty()) o << " none";
  for (const auto& f : r.faults_raised) o << ' ' << f;
  o << '\n';
  for (const auto& [zone, v] : r.zone_max_speed) {
    std::snprintf(buf, sizeof buf, "  zone %s top speed %.2f m/s\n", zone.c_str(), v);
    o << buf;
  }
  for (const auto& f : r.failures) o << "  " << f << '\n';
  return o.str();
}

}  // namespace tug::sim
