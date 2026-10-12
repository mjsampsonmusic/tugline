# Safety requirements

Each requirement traces to a hazard in [hazard_analysis.md](hazard_analysis.md),
to the code that implements it (`// Implements: SR-xxx`), and to the tests and
scenarios that verify it (`// Verifies: SR-xxx`, `covers SR-xxx`). The
generated [traceability matrix](traceability.md) shows the links, and CI fails
if any requirement is missing code or a test.

The wording is my own. The ideas come from the published scope of ANSI/ITSDF
B56.5 and ISO 3691-4 (personnel detection, speed-dependent protective fields,
operating zones, emergency stop, stop categories from IEC 60204-1), but this
is a learning project, not a certified implementation, and nothing here
quotes or claims compliance with those standards.

Numbers come from `include/tugline/config.h`.

| ID | Requirement | Hazard | Method |
|----|-------------|--------|--------|
| SR-001 | When an object is inside the protective field for the vehicle's current speed band, the vehicle shall make a Category 2 protective stop. | HAZ-01, HAZ-02 | Unit test, scenario |
| SR-002 | Each protective field shall be at least as long as the stopping distance from its band's top speed (reaction time 0.17 s plus braking at 1.0 m/s²) plus a 0.10 m margin, and never shorter than 0.30 m. | HAZ-01 | Unit test |
| SR-003 | The vehicle shall not exceed the top speed of the fastest band whose protective field is clear. | HAZ-01 | Unit test, scenario |
| SR-004 | When an object is inside the warning field for the current band, speed shall be limited to 0.3 m/s. | HAZ-01 | Unit test, scenario |
| SR-005 | Objects 70 mm wide shall be detected anywhere in every protective field. A single isolated return, or a field violation seen in only one scan, shall not cause a stop. | HAZ-01, HAZ-07 | Unit test, scenario |
| SR-006 | After a protective stop the vehicle shall resume only when every stop condition has been clear for 1.0 s without a break. | HAZ-02 | Unit test, scenario |
| SR-007 | Speed shall not exceed a zone's limit while the vehicle is inside it, and the vehicle shall begin slowing early enough to reach the limit by the zone boundary. This shall hold even if navigation ignores the zone. | HAZ-03 | Unit test, scenario |
| SR-008 | The route planner shall never use a segment that touches a no-entry zone, and the safety layer shall stop the vehicle before its front reaches one. | HAZ-04 | Unit test, scenario |
| SR-009 | When the emergency stop opens, the vehicle shall make a Category 0 stop (drives disabled, brakes applied) in the same control cycle. | HAZ-05 | Integration test, scenario |
| SR-010 | An emergency stop shall stay latched until the button is released and the reset button is pressed (a new press, not one held from before). After reset the vehicle shall stay idle until the fleet manager sends RESUME. | HAZ-05 | Unit test, integration test, scenario |
| SR-011 | If the two e-stop channels disagree for 50 ms or more, the vehicle shall stop, report ESTOP_DISCREPANCY, and refuse reset until both channels have opened together. | HAZ-05 | Unit test, scenario |
| SR-012 | If no e-stop status frame arrives for 100 ms, the e-stop shall be treated as pressed and latched. | HAZ-05 | Unit test |
| SR-013 | If no valid scan (correct CRC) has arrived for 200 ms, the vehicle shall make a protective stop. | HAZ-06 | Unit test, scenario |
| SR-014 | If the fleet manager heartbeat is missing for 500 ms, the vehicle shall make a protective stop. | HAZ-08 | Unit test, scenario |
| SR-015 | If measured speed stays more than 0.10 m/s above the allowed-speed envelope for 200 ms, the vehicle shall make a Category 0 stop and latch an OVERSPEED fault. The envelope may fall no faster than the protective deceleration, so a normal stop is never flagged. | HAZ-09 | Unit test, scenario |
| SR-016 | If measured speed differs from commanded speed by more than 0.25 m/s for 300 ms, the vehicle shall make a Category 1 stop and latch a DRIVE_TRACKING fault. | HAZ-09 | Unit test, scenario |
| SR-017 | A conveyor transfer shall start only when the vehicle is docked within 5 cm and 3 degrees and standing still, and the vehicle shall not move until the transfer has finished or failed. | HAZ-10 | Unit test, scenario |
| SR-018 | Every conveyor handshake step shall have a timeout. On timeout or refusal the rollers shall stop, the vehicle shall send ABORT, and the job shall be reported failed. | HAZ-10 | Unit test, scenario |
| SR-019 | The vehicle shall turn in place only when no object is within its swept radius plus 0.15 m. | HAZ-11 | Unit test, scenario |
| SR-020 | The vehicle shall not leave BOOT until the scanner, drives, gyro, e-stop circuit, and fleet link have all reported. If any is missing after 2 s it shall enter FAULT. | HAZ-06, HAZ-12 | Integration test, scenario |
| SR-021 | If wheel feedback is missing for 100 ms, the vehicle shall make a Category 1 stop and latch DRIVE_FEEDBACK_LOST until a reset with feedback present. | HAZ-09 | Integration test, scenario |
| SR-022 | Every drive command frame shall carry a rolling counter and a CRC-8 so the drive can reject corrupted or repeated frames. | HAZ-09 | Unit test, integration test |
