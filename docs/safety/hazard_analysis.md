# Hazard analysis

A simple hazard log for the simulated vehicle: what can go wrong, how bad it
would be, and which requirements reduce the risk. Severity and likelihood use
a 1 to 4 scale (4 is worst); risk is their product. "After" assumes the listed
requirements work as specified and are verified.

This is a learning exercise in the method, not a certified risk assessment.

| ID | Hazard | Cause | Severity | Likelihood before | Risk before | Mitigation | Likelihood after | Risk after |
|----|--------|-------|----------|-------------------|-------------|------------|------------------|------------|
| HAZ-01 | Vehicle strikes a person or object in its path | Object in the travel corridor at speed | 4 | 3 | 12 | SR-001 to SR-005 | 1 | 4 |
| HAZ-02 | Vehicle restarts into a person who is still close | Resume as soon as the field clears for one scan | 4 | 2 | 8 | SR-001, SR-006 | 1 | 4 |
| HAZ-03 | Vehicle enters a pedestrian area too fast | Navigation error or zone ignored | 3 | 3 | 9 | SR-007 | 1 | 3 |
| HAZ-04 | Vehicle enters a closed area (maintenance, spill) | Bad route or drift | 3 | 2 | 6 | SR-008 | 1 | 3 |
| HAZ-05 | Emergency stop fails to stop the vehicle, or it restarts on its own | Wiring fault, lost signal, reset logic | 4 | 2 | 8 | SR-009 to SR-012 | 1 | 4 |
| HAZ-06 | Vehicle drives blind | Scanner disconnected or sending corrupt data | 4 | 2 | 8 | SR-013, SR-020 | 1 | 4 |
| HAZ-07 | Nuisance stops from dust or reflections | Single false returns | 1 | 4 | 4 | SR-005 | 2 | 2 |
| HAZ-08 | Fleet loses control of a moving vehicle | Network or fleet manager outage | 2 | 2 | 4 | SR-014 | 1 | 2 |
| HAZ-09 | Drive runs faster or slower than commanded | Motor controller fault, dragging brake, bad frame | 4 | 2 | 8 | SR-015, SR-016, SR-021, SR-022 | 1 | 4 |
| HAZ-10 | Load falls or is crushed during a conveyor transfer | Vehicle moves mid-transfer, PLC stops answering | 3 | 2 | 6 | SR-017, SR-018 | 1 | 3 |
| HAZ-11 | Vehicle corner sweeps into a person while turning in place | Rotation started with someone beside it | 3 | 2 | 6 | SR-019 | 1 | 3 |
| HAZ-12 | Vehicle starts with a missing or broken safety input | Hardware not connected at power-on | 4 | 1 | 4 | SR-020 | 1 | 4 |

## Known limits of this model

* The protective field is a straight rectangle ahead of the vehicle. On a
  curve it looks along the current heading, not along the path. Real vehicles
  switch to curved fields when turning.
* Zone checks use the vehicle's own position estimate. A real system would add
  an independent position reference (floor markers or RFID) for safety zones.
* The scanner is simulated as one 360 degree sensor at the vehicle center,
  standing in for two corner scanners merged into one view.
* There is no reverse driving and no manual (pendant) mode.
