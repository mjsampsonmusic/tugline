import csv
import re
from pathlib import Path

import analyze_run as ar

ROOT = Path(__file__).resolve().parents[2]
FIELDS = ("t,x,y,theta,est_x,est_y,est_theta,v_true,v_meas,v_cmd,w_cmd,state,job_phase,allowed,"
          "band,stop,reasons,zone,clearance,nearest,rollers,load").split(",")


def write_run(tmp: Path, rows: list[dict], events: str = "") -> Path:
    run = tmp / "run"
    run.mkdir()
    with (run / "telemetry.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        for r in rows:
            full = {k: 0 for k in FIELDS}
            full.update({"state": "AUTO", "job_phase": "DRIVE", "stop": "NONE", "zone": "", "nearest": "wall"})
            full.update(r)
            w.writerow(full)
    (run / "events.log").write_text(events)
    return run


def braking_run():
    """Drive at 1 m/s, protective stop at t=1.0, brake at 1 m/s^2."""
    rows, x, v = [], 0.0, 1.0
    for i in range(150):
        t = i * 0.02
        state = "AUTO" if t < 1.0 else "PROTECTIVE_STOP"
        if t >= 1.0:
            v = max(0.0, v - 0.02)
        x += v * 0.02
        rows.append({"t": round(t, 2), "x": x, "y": 0, "v_true": v, "v_cmd": v, "allowed": 1.5 if t < 1 else 0,
                     "state": state, "reasons": 1 if t >= 1.0 else 0, "clearance": 2.0 - x * 0.1,
                     "zone": "WALKWAY" if 0.5 < x < 0.8 else "", "nearest": "box"})
    return rows


def test_finds_the_stop_and_measures_it(tmp_path):
    run = write_run(tmp_path, braking_run(), "    1.000 FAULT RAISED SCAN_STALE\n")
    rows = ar.load_rows(run / "telemetry.csv")
    rep = ar.analyze(rows, {"WALKWAY": 0.5}, ar.load_faults(run / "events.log"))
    assert len(rep.stops) == 1
    s = rep.stops[0]
    assert s.state == "PROTECTIVE_STOP"
    assert s.reasons == "FIELD_PROTECTIVE"
    assert abs(s.t - 1.0) < 1e-9
    assert abs(s.time_to_stop - 0.98) < 0.03
    assert abs(s.distance_to_stop - 0.5) < 0.03  # v^2 / 2a
    assert rep.faults == [(1.0, "SCAN_STALE")]
    text = ar.render(rep, "demo")
    assert "OVER LIMIT" in text  # 1 m/s inside a 0.5 m/s zone
    assert "SCAN_STALE" in text


def test_zone_limits_come_from_the_map():
    limits = ar.load_zone_limits(ROOT / "maps/warehouse.map")
    assert limits == {"WALKWAY": 0.5, "DOCK_DOOR": 1.0, "MAINT": 0.0}


def test_reason_names_match_the_cpp_header():
    header = (ROOT / "include/tugline/safety.h").read_text()
    cpp = {1 << int(bit): name for name, bit in re.findall(r"constexpr uint16_t k(\w+) = 1u << (\d+);", header)}
    assert len(cpp) == len(ar.REASONS)
    for bit, name in ar.REASONS.items():
        camel = "".join(part.capitalize() for part in name.lower().split("_"))
        assert cpp[bit].lower() == camel.lower(), (bit, name, cpp[bit])


def test_describe_reasons():
    assert ar.describe_reasons(0) == "-"
    assert ar.describe_reasons((1 << 4) | (1 << 2)) == "ZONE_LIMIT|ESTOP"


def test_plot_writes_a_png(tmp_path):
    run = write_run(tmp_path, braking_run())
    rows = ar.load_rows(run / "telemetry.csv")
    rep = ar.analyze(rows, {}, [])
    out = tmp_path / "chart.png"
    ar.plot(rows, rep, out)
    assert out.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"
