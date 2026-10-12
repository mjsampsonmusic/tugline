#!/usr/bin/env python3
"""Run report for one simulator run (the output folder of `tugsim --out`).

Answers the questions you ask when a vehicle stopped somewhere it should not
have, or did not stop where it should:

  * every stop: when, why, how fast it was going, how long and how far it
    took to stand still, and how close the nearest object got
  * top speed in each zone against the zone's limit
  * time spent in each vehicle state, and every fault raised

Usage:
  tools/analyze_run.py runs/pedestrian_crossing
  tools/analyze_run.py runs/pedestrian_crossing --plot speed.png
"""
from __future__ import annotations

import argparse
import csv
import re
import sys
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path

# Mirrors the reason bits in include/tugline/safety.h. A unit test checks that
# the two lists stay identical.
REASONS = {
    1 << 0: "FIELD_PROTECTIVE",
    1 << 1: "FIELD_WARNING",
    1 << 2: "ZONE_LIMIT",
    1 << 3: "NO_ENTRY",
    1 << 4: "ESTOP",
    1 << 5: "SCAN_STALE",
    1 << 6: "COMMS_LOST",
    1 << 7: "OVERSPEED",
    1 << 8: "FAULT",
    1 << 9: "ROTATION_BLOCKED",
    1 << 10: "RESUME_HOLD",
}
STOP_STATES = {"PROTECTIVE_STOP", "ESTOP", "FAULT"}
STANDSTILL = 0.01  # m/s


def describe_reasons(bits: int) -> str:
    names = [name for bit, name in REASONS.items() if bits & bit]
    return "|".join(names) if names else "-"


@dataclass
class StopEvent:
    state: str
    t: float
    reasons: str
    speed: float
    time_to_stop: float | None
    distance_to_stop: float | None
    clearance_at_stop: float | None
    nearest: str


@dataclass
class Report:
    duration: float
    distance: float
    top_speed: float
    state_time: dict[str, float]
    stops: list[StopEvent]
    zone_top_speed: dict[str, float]
    zone_limits: dict[str, float]
    faults: list[tuple[float, str]]
    min_clearance: float
    min_clearance_t: float
    min_clearance_obj: str


def load_rows(path: Path) -> list[dict]:
    with path.open(newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError(f"{path} has no rows")
    for r in rows:
        for k in ("t", "x", "y", "v_true", "v_cmd", "allowed", "clearance"):
            r[k] = float(r[k])
        r["reasons"] = int(r["reasons"])
    return rows


def load_zone_limits(map_path: Path | None) -> dict[str, float]:
    limits: dict[str, float] = {}
    if map_path is None or not map_path.exists():
        return limits
    for line in map_path.read_text().splitlines():
        parts = line.split("#", 1)[0].split()
        if len(parts) >= 7 and parts[0] == "zone":
            limits[parts[1]] = 0.0 if parts[2] == "noentry" else float(parts[7])
    return limits


def load_faults(path: Path) -> list[tuple[float, str]]:
    faults = []
    if path.exists():
        for line in path.read_text().splitlines():
            m = re.match(r"\s*([\d.]+)\s+FAULT RAISED (\S+)", line)
            if m:
                faults.append((float(m.group(1)), m.group(2)))
    return faults


def analyze(rows: list[dict], zone_limits: dict[str, float], faults: list[tuple[float, str]]) -> Report:
    dt = rows[1]["t"] - rows[0]["t"] if len(rows) > 1 else 0.02
    state_time: dict[str, float] = defaultdict(float)
    zone_top: dict[str, float] = defaultdict(float)
    distance = 0.0
    for prev, r in zip([None] + rows[:-1], rows):
        state_time[r["state"]] += dt
        if r["zone"]:
            zone_top[r["zone"]] = max(zone_top[r["zone"]], r["v_true"])
        if prev is not None:
            distance += ((r["x"] - prev["x"]) ** 2 + (r["y"] - prev["y"]) ** 2) ** 0.5

    stops: list[StopEvent] = []
    for i, r in enumerate(rows):
        entering = r["state"] in STOP_STATES and (i == 0 or rows[i - 1]["state"] != r["state"])
        if not entering:
            continue
        t_stop = d_stop = clr = None
        nearest = r["nearest"]
        for j in range(i, len(rows)):
            if rows[j]["v_true"] < STANDSTILL:
                t_stop = rows[j]["t"] - r["t"]
                d_stop = sum(
                    ((rows[k]["x"] - rows[k - 1]["x"]) ** 2 + (rows[k]["y"] - rows[k - 1]["y"]) ** 2) ** 0.5
                    for k in range(i + 1, j + 1)
                )
                clr = rows[j]["clearance"]
                nearest = rows[j]["nearest"]
                break
        stops.append(StopEvent(r["state"], r["t"], describe_reasons(r["reasons"]), r["v_true"], t_stop, d_stop, clr, nearest))

    low = min(rows, key=lambda r: r["clearance"])
    return Report(
        duration=rows[-1]["t"] - rows[0]["t"],
        distance=distance,
        top_speed=max(r["v_true"] for r in rows),
        state_time=dict(state_time),
        stops=stops,
        zone_top_speed=dict(zone_top),
        zone_limits=zone_limits,
        faults=faults,
        min_clearance=low["clearance"],
        min_clearance_t=low["t"],
        min_clearance_obj=low["nearest"],
    )


def fmt(v: float | None, unit: str) -> str:
    return "never" if v is None else f"{v:.2f} {unit}"


def render(rep: Report, name: str) -> str:
    out = [f"Run report: {name}", ""]
    out.append(f"Duration {rep.duration:.1f} s, distance {rep.distance:.1f} m, top speed {rep.top_speed:.2f} m/s")
    out.append(f"Closest approach {rep.min_clearance:.3f} m to {rep.min_clearance_obj} at t={rep.min_clearance_t:.2f} s")
    out.append("")
    out.append("Time in each state:")
    for s, t in sorted(rep.state_time.items(), key=lambda kv: -kv[1]):
        out.append(f"  {s:<16} {t:7.2f} s")
    out.append("")
    out.append(f"Stops ({len(rep.stops)}):")
    if not rep.stops:
        out.append("  none")
    for s in rep.stops:
        out.append(
            f"  t={s.t:7.2f}  {s.state:<15} at {s.speed:.2f} m/s  cause {s.reasons}"
            f"  -> standstill after {fmt(s.time_to_stop, 's')}, {fmt(s.distance_to_stop, 'm')}"
            f"  clearance {fmt(s.clearance_at_stop, 'm')} to {s.nearest}"
        )
    out.append("")
    out.append("Zone speed check:")
    if not rep.zone_top_speed:
        out.append("  vehicle never entered a zone")
    for zone, v in sorted(rep.zone_top_speed.items()):
        limit = rep.zone_limits.get(zone)
        if limit is None:
            out.append(f"  {zone:<12} top {v:.2f} m/s (limit unknown)")
        else:
            verdict = "OK" if v <= limit + 0.05 else "OVER LIMIT"
            out.append(f"  {zone:<12} top {v:.2f} m/s, limit {limit:.2f} m/s  {verdict}")
    out.append("")
    out.append("Faults raised:")
    if not rep.faults:
        out.append("  none")
    for t, f in rep.faults:
        out.append(f"  t={t:7.2f}  {f}")
    return "\n".join(out) + "\n"


def plot(rows: list[dict], rep: Report, out: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = [r["t"] for r in rows]
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 6), sharex=True, gridspec_kw={"height_ratios": [2, 1]})
    ax1.plot(t, [r["allowed"] for r in rows], color="#9aa5b1", lw=1, label="allowed by safety layer")
    ax1.plot(t, [r["v_cmd"] for r in rows], color="#3d6fb6", lw=1, label="commanded")
    ax1.plot(t, [r["v_true"] for r in rows], color="#1b1f24", lw=1.6, label="actual")
    start = None
    for i, r in enumerate(rows):
        in_stop = r["state"] in STOP_STATES
        if in_stop and start is None:
            start = r["t"]
        if start is not None and (not in_stop or i == len(rows) - 1):
            ax1.axvspan(start, r["t"], color="#d9534f", alpha=0.12, lw=0)
            start = None
    ax1.set_ylabel("speed (m/s)")
    ax1.set_ylim(0, max(1.7, rep.top_speed + 0.1))
    ax1.legend(loc="upper right", fontsize=8, frameon=False)
    ax1.set_title("Speed (shaded: stopped by safety)", fontsize=10, loc="left")
    ax2.plot(t, [min(r["clearance"], 3.0) for r in rows], color="#2e7d4f", lw=1.2)
    ax2.set_ylabel("clearance (m)")
    ax2.set_xlabel("time (s)")
    ax2.set_ylim(0, 3.0)
    for ax in (ax1, ax2):
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(axis="y", alpha=0.3)
    fig.tight_layout()
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=120)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--map", type=Path, default=Path(__file__).resolve().parent.parent / "maps/warehouse.map")
    parser.add_argument("--plot", type=Path, help="write a speed and clearance chart to this PNG")
    args = parser.parse_args(argv)

    rows = load_rows(args.run_dir / "telemetry.csv")
    rep = analyze(rows, load_zone_limits(args.map), load_faults(args.run_dir / "events.log"))
    print(render(rep, args.run_dir.name), end="")
    if args.plot:
        plot(rows, rep, args.plot)
        print(f"\nchart written to {args.plot}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
