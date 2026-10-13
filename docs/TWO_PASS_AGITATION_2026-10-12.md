# Two-pass scoring agitation - October 12

One held scoring request now gets one two-pass sequence:

1. Move halfway from the captured starting length toward the saved inward endpoint.
2. After both fresh calibrated carriage positions confirm halfway arrival, ramp outward by
   0.25 inch over 0.12 second. On a short stroke this reset is limited to the starting length.
3. Confirm actual outward progress from both sides, then move to the same inward endpoint at
   1.5 times the first inward target speed. Hold there for the rest of the shot.

The normal endpoint remains 7 inches in the calibrated API; it does not command the old fully-in
5-inch position. Starting length, endpoint and reference pace are captured once per held shot.
The existing saved ShuffleSecondsPerStroke setting (default 0.65 s) defines a full-stroke reference
at first-pass speed, not the complete two-pass duration. For a 12.55-to-7-inch stroke the commanded
motion is about 0.68 s; encoder confirmation may add up to 0.35 active seconds at each checkpoint.
Actual speed remains subject to the unchanged motor/current/voltage limits and physical loading.

Arrival uses fresh, homed/calibrated paired position/current data; it does not use the mechanism's
0.25-inch arrival tolerance to claim a 0.25-inch reset completed. Both sides must actually move
outward relative to their confirmed first-pass positions. A bind, untrusted/racked feedback or
missing outward progress skips/cancels the reset and continues inward; there is no repeated
outward attempt in the same shot. Already-tucked/negligible travel or a zero reference time holds
the safe endpoint without reopening.

Near-speed preparation may start agitation with the feeder off, as before. Once shooting begins,
subsequent readiness pauses freeze the target, phase and confirmation budget. SCORE continues its
floor/feeder outputs and inward roller assist through the carriage reset; the rollers never eject
for this feature. The existing endpoint intake assist remains. Shoot release, disable, mode exit,
intake/eject/unjam/homing reset the sequence through the existing coordinator paths.

Telemetry includes HopperManager/AgitationPhase, AgitationReopenConfirmed and AgitationSkippedReason,
plus signed SweepTargetSpeedInchesPerSecond (positive inward, negative outward; zero when paused).
Console's existing knob is labeled Agitation reference sweep time and retains its persisted key.
Saved shot table, RPM/hood tuning, travel calibration, collection power, bump guards and the current
closer-center two-pass autonomous routes remain. The robot is offline; physical motion and loaded
ball flow need a disabled deployment followed by a controlled check after maintenance.
