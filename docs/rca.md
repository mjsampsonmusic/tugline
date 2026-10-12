# Root cause analyses

Three real problems the scenario suite caught while I was building this. Each
one has a regression test so it cannot come back unnoticed.

## RCA-001: vehicle stuck turning in place beside a conveyor

**Symptom.** In `plc_no_response`, after the failed transfer at P1 the vehicle
began a 180 degree turn and then sat in PROTECTIVE_STOP for the rest of the run.
Reasons logged: `FIELD_PROTECTIVE|FIELD_WARNING`. No person or box was near it.

**Data.** Telemetry showed the heading frozen partway through the turn, speed
zero, and the closest object `conveyor_P1`, 1.0 m from the vehicle center.

**Root cause.** The forward protective field (a rectangle ahead of the bumper)
was still checked while turning in place. At diagonal headings its far corner
reaches about 1.03 m from the center, so it swept over the conveyor. The stop
also froze the turn, so the field never cleared: a deadlock that would need an
operator on a real floor.

**Fix.** While turning in place, the swept-circle check (SR-019, 0.87 m) replaces
the forward fields. The forward fields come back the moment the turn ends.

**Verification.** `plc_no_response` now finishes its second job.
Regression test: `MonitorTest.ForwardFieldDoesNotApplyWhileRotatingInPlace`.

## RCA-002: nuisance stops in dusty air

**Symptom.** `dusty_air` (20 times the normal rate of false returns) made four
protective stops in the first 28 seconds with nothing in the aisle.

**Root cause.** Single false returns were already filtered, but two false
returns on neighboring beams at similar ranges form a two-point cluster and pass
that filter. At this dust rate that happens several times a minute inside the
1.5 m/s field.

**Fix.** Multiple sampling: a field counts as violated only if it is violated
in two scans in a row. Dust lands in a new place each scan, so it drops out.
This adds one scan (40 ms) to the reaction time, so the reaction time in the
stopping-distance model went from 0.15 s to 0.17 s and every protective field
got longer to match (1.45 m to 1.48 m at 1.5 m/s).

**Verification.** `dusty_air` passes with zero protective stops. Unit tests:
`Fields.ConfirmNeedsTwoConsecutiveScans`, and SR-002's field-length test
re-checks every band against the new reaction time.

## RCA-003: wrong fault reported when wheel feedback was lost

**Symptom.** `drive_feedback_loss` raised OVERSPEED as well as
DRIVE_FEEDBACK_LOST, and the vehicle braked with a Category 0 stop instead of
the planned Category 1. A technician reading the log would chase the wrong part.

**Root cause.** When feedback frames stopped, the last speed reading (1.5 m/s)
stayed in memory. The fault stop lowered the allowed-speed envelope, and after
200 ms the stale reading looked like overspeed.

**Fix.** The speed monitor pauses while wheel feedback is stale. The
feedback-loss fault (SR-021) owns that case.

**Verification.** The scenario now also expects `fault_not_raised OVERSPEED`.
Unit test: `SpeedMonitor.StaleFeedbackIsNotJudged`.
