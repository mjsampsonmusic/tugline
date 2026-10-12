# Tugline

Onboard control software for a simulated warehouse AGV (automated guided
vehicle), written in C++17. It drives routes between stations, docks beside
fixed conveyors and hands loads off over a CAN handshake with the conveyor's
PLC, and runs a safety layer that stops the vehicle for people, objects,
e-stops, and failed hardware.

The controller only sees the world as CAN frames and serial bytes, the same way
it would on a real vehicle. A closed-loop simulator supplies those: a warehouse
with racks, conveyors, and people walking, a safety scanner, wheel drives with
motor lag and brakes, a gyro, a conveyor PLC, and a fleet manager.

![Speed and clearance during the pedestrian crossing scenario](docs/img/pedestrian_crossing.png)

*A person crosses the aisle ahead of the vehicle. It slows inside the walkway,
stops twice (shaded), waits a full second after the person is clear, and
finishes the job. Closest approach: 0.25 m.*

## What it does

| Area | In this repo |
|------|--------------|
| Motion control and navigation | A* route planning that costs travel time and avoids no-entry zones, pure pursuit path following, speed planning for corners, zones, and docking, turning in place, wheel odometry fused with a gyro (complementary filter) |
| Vehicle state management | Table-driven state machine (BOOT, IDLE, AUTO, PROTECTIVE_STOP, ESTOP, FAULT); every state and event pair is tested |
| Safety functions | Speed-dependent protective and warning fields, two-scan confirmation against dust, speed and zone enforcement, dual-channel e-stop with latch and reset, speed ramp monitoring, drive following error, watchdogs on every input |
| Embedded interfaces | CAN message set with CRC-8 and rolling counters, a COBS-framed serial scanner link with CRC-16, a candump-format bus log, and a `tugdump` bus decoder |
| Integration with PLC and fleet control | Load transfer handshake with a conveyor PLC (timeouts on every step), fleet dispatch, resume, reset, and heartbeat |
| Error handling and diagnostics | Fault codes with severity, active and history counts, broadcast as diagnostic frames |
| Traceability | 22 safety requirements, each linked to its hazard, code, tests, and scenarios; CI fails on any gap |
| Testing | Unit, integration, and 17 closed-loop scenario regression tests, run under GCC, Clang, AddressSanitizer, and UndefinedBehaviorSanitizer |
| Root cause analysis | [Three real bugs](docs/rca.md) the scenarios caught during development, each with a fix and a regression test |

## Build and run

Needs CMake 3.20+, a C++17 compiler, and Ninja (optional). Tests download
GoogleTest automatically.

```sh
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure        # 145 tests

./build/tugsim scenarios/*.scn --out runs          # run every scenario
./build/tugdump runs/nominal_mission/can.log --id 0x300,0x301   # conveyor handshake trace
python3 tools/analyze_run.py runs/pedestrian_crossing --plot chart.png
python3 tools/traceability.py --check
```

Sanitizer build: add `-DTUGLINE_SANITIZE=ON`.

## Scenarios

Each scenario is a short text file: a start node, fleet jobs, people and boxes,
timed faults to inject, and the expected outcome. The suite runs every one on
each commit.

| Scenario | What happens | What must hold |
|----------|--------------|----------------|
| nominal_mission | Load at P1, unload at D2, return home | 3 jobs done, no stops, walkway speed held |
| pedestrian_crossing | Person crosses the aisle ahead | Stops, no contact, resumes after 1 s clear |
| pallet_in_aisle | Pallet left in the aisle, removed later | Stops short, holds, resumes 1 s after removal |
| spin_blocked_by_person | Person walks past while the vehicle turns in place | Turn pauses until they are clear |
| walkway_safety_layer_only | Navigation ignores zones on purpose | Safety layer alone holds 0.5 m/s in the walkway |
| no_entry_reroute | Shortest route crosses a closed area | Planner goes around it |
| estop_press_and_reset | E-stop at full speed | Brakes the same cycle, waits for reset and fleet resume |
| estop_channel_fault | One e-stop channel opens alone | Discrepancy fault, reset refused until both channels cycle |
| fleet_comms_loss | Fleet heartbeat drops for 2 s | Protective stop, resumes after recovery |
| scanner_crc_errors | Every scanner frame corrupted for 1 s | CRC rejects them, stale-scan stop, recovers |
| dusty_air | 20x normal false returns | No nuisance stops |
| plc_no_response | Conveyor PLC never answers | Timeout, rollers off, job reported failed |
| motor_runaway | Drive runs 50% fast | Overspeed caught in 0.26 s, brakes |
| weak_drive | Drive runs 40% slow | Following error fault, reset after repair |
| drive_feedback_loss | Wheel feedback stops | Controlled fault stop |
| gyro_loss | Gyro offline for 20 s | Falls back to encoders, job finishes |
| boot_without_scanner | Scanner unplugged at power-on | Self-test fails, vehicle never moves |

## Safety process

* [Hazard analysis](docs/safety/hazard_analysis.md): 12 hazards with severity
  and likelihood before and after mitigation.
* [Requirements](docs/safety/requirements.md): 22 requirements (SR-001 to
  SR-022), each tied to a hazard.
* [Traceability matrix](docs/safety/traceability.md): generated from
  `Implements:` tags in the code, `Verifies:` tags on tests, and `covers` lines
  in scenarios. `tools/traceability.py --check` fails CI if a requirement has no
  code or no test, a tag names an unknown requirement, or the matrix is stale.

Field lengths come from a stopping model: reaction time (two scans, one control
cycle, drive lag) plus braking at 1.0 m/s², plus a margin. At 1.5 m/s the
protective field is 1.48 m.

The concepts follow the published scope of ANSI/ITSDF B56.5 and ISO 3691-4
(personnel detection, protective fields, operating zones, stop categories).
This is a learning project, not a certified implementation.

## Vehicle states

| From | Event | To |
|------|-------|----|
| BOOT | self-test passed / failed / e-stop | IDLE / FAULT / ESTOP |
| IDLE | job started or resume / e-stop / critical fault | AUTO / ESTOP / FAULT |
| AUTO | job finished / protective stop / e-stop / critical fault | IDLE / PROTECTIVE_STOP / ESTOP / FAULT |
| PROTECTIVE_STOP | cleared / job finished / e-stop / critical fault | AUTO / IDLE / ESTOP / FAULT |
| ESTOP | reset (button released, reset pressed) | IDLE |
| FAULT | fleet reset with no critical fault active / e-stop | IDLE / ESTOP |

Anything else is rejected and logged.

## CAN messages

| ID | Name | Direction | Contents |
|----|------|-----------|----------|
| 0x010 | ESTOP | safety I/O to vehicle | two channels, reset button, counter |
| 0x080 | SAFETY_STATE | vehicle | state, stop category, reason bits, field band, allowed speed |
| 0x100 | DRIVE_CMD | vehicle to drives | wheel speeds, enable, brake, rolling counter, CRC-8 |
| 0x180 | WHEEL_FB | drives to vehicle | encoder ticks and wheel speeds |
| 0x190 | IMU | gyro to vehicle | yaw rate |
| 0x300 / 0x301 | PLC_TO_AGV / AGV_TO_PLC | conveyor handshake | station, step, sequence number |
| 0x400 | VEHICLE_STATUS | vehicle to fleet | state, position, heading, jobs finished |
| 0x500 | FLEET_CMD | fleet to vehicle | dispatch, resume, reset |
| 0x700 / 0x701 | HEARTBEAT | both ways | counter |
| 0x7E0 | DIAG | vehicle | fault code, severity, active, count |

Logs use the Linux `candump -l` format, so the same decoder works on a log from
real hardware.

## Layout

```
include/tugline, src/   onboard software (no simulator code)
sim/                    world, vehicle physics, PLC and fleet, scenario runner, tugsim
tools/                  tugdump, analyze_run.py, traceability.py
scenarios/, maps/       test scenarios and the demo warehouse
tests/                  GoogleTest suites and Python tool tests
docs/                   safety documents, root cause analyses
```

## Limits

Everything runs in simulation. There is no real hardware, no RTOS, and no
industrial Ethernet. The protective field is a straight rectangle (no curved
fields on turns), zone checks trust the vehicle's own position estimate, and
there is no reverse or manual mode. The hazard analysis lists these.

Built by Mitchell Sampson with Claude (Anthropic) as a pair programmer.
