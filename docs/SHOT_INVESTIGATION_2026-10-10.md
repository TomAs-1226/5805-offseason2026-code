# Shot investigation before the first match

Two independent specialists traced the deployed shot/vision path and analyzed the recorded
flywheel/hood behavior. A second source review checked the control model and native motor path.
The comparison uses deployed Numbers `dbc4842`, the pre-investigation candidate `81c3dbf`, included
Catalyst `973fe04`, and Team 581 `649dae6fc80779b1bc2dac7d0db4b810ca5ba6ee`.

## What the recordings actually establish

Thomas confirms the practice overshoot used **RT normal shooting**, not force shooting.
The six downloaded WPILogs contain stationary/pit activity, not the moving practice match.
Desktop `auto.mp4` and `match.mp4` show the reported events but cannot supply synchronized
pose, RPM or hood telemetry. We cannot identify one definitive cause for each practice miss.

The separate October 8 enabled-run CSVs do demonstrate incorrect speed tracking in normal SCORE:

| Recording / elapsed time | Actual / native goal RPM | Motion | Hood actual minus goal | Battery / localization |
| --- | --- | --- | --- | --- |
| run-204525 / 9.676 s | 1664.880 / 1402.746 (**+262.134**, +18.69%) | 0.0081 m/s | -0.0366 deg | 11.612 V / TRUSTED |
| run-205030 / worst SCORE sample | actual minus goal **-479.496** | 1.0204 m/s | -0.6355 deg; all 67 SCORE samples within 3 deg | 10.230 V / TRUSTED |
| run-210106 / 25.100 s | 1191.798 / 1811.670 (**-619.872**) | 0.5826 m/s | -0.596 deg | 8.656 V; Systemcore 8.058 V |

The first row is particularly useful: substantial overspeed exists while stationary, with accepted
vision and the encoder at its requested hood angle. Motion compensation, vision loss and hood lag
are therefore **not necessary** to produce the recorded speed error. Encoder agreement does not
independently prove the physical hood reference or ball exit angle.

Across 825 normal SCORE samples in run-204525, the mean speed error is +86.99 RPM. Across 67 in
run-205030 it is -176.86 RPM. Recorded applied gains are kP=3 A/RPS, kS=6.4 A and kV=0.13 A/RPS,
with no pending/error indication; global trim is 1 and hood offset 0. These files did not record
the additive feedforward or feeder current, so they cannot prove which load/FF event caused a peak.
Samples within a run are correlated; they are not hundreds of independent shots.

## Confirmed deployed port defects

**Normal RT could shoot blind with no active heading check.** The deployed `prepareScoreRequest()`
selected PREPARE_FALLBACK_SCORE when localization was unhealthy. Fallback was not an active
NumbersAiming mode, so its heading answer was permissive. Once the pose had ever been placed,
the score range still came from live odometry even when localization was LOST. Team 581 instead
substitutes a known fallback XY and continues actively aiming. A stale range and driver heading
could therefore select the wrong speed/hood and shoot in the wrong direction under ordinary RT.
The earlier overnight change already removes automatic blind fallback from normal held requests.

For a source-only counterexample, a stale 2.79 m range while physically at 1.42 m selects 1560
instead of 1350 RPM and 23.42 instead of 12.5 degrees before travel clamping. These are example
inputs, not distances established from the video.

**Normal SCORE could reenter through stale readiness.** Active SCORE previously accepted +/-300 RPM.
If heading/pose interrupted it for one loop, the falling-edge debounce could remain true in
PREPARE_SCORE despite the tighter +/-50 RPM raw test being false. The preparation gate used only
the debounced answer. Normal SCORE could also ignore persistent speed error if optional
CancelInProgressShot was disabled. Both cases need independent measured-speed regressions.

**Moving-shot lead used requested motion.** Numbers used a governed command multiplied by a slowly
learned delivery factor; 581 uses measured drivetrain velocity. A scalar cannot represent braking
momentum after command zero or actual motion opposite a reversal command. Stalled, braking and
reversal cases must vary measured and requested vectors independently. This difference cannot
explain the stationary row above, but is a credible separate moving-shot defect.

## Why matching tables and passing simulation were insufficient

No factor-of-60, extra 11-degree hood offset, omitted rear-shooter half-turn, or stationary
center-distance subtraction defect was demonstrated. The scoring/feed lookup tables match the
published 581 defaults, whose regression flags default false. Matching requested values still
does not establish matching measured speed, squeeze, physical zero, delivery efficiency or range.

Numbers reduced hardware kP from 581's 14 to 3 A/RPS after earlier hunting, but retains the
15/20 A early feedforward and feeder-current load table. With proportional current control,
unbalanced positive feedforward can create overspeed; too little compensation or voltage/current
saturation can cause underspeed under load. Do not copy kP=14 or increase every RPM to fix both.

The steel flywheel added J*3^2 reflected inertia: estimated total inertia rose from 0.0039 to
0.011011 kg m^2, about 2.823 times. Hardware gains were unchanged. An ideal four-motor P-only
perturbation model gives a response time of about 0.298 s at kP=3 versus 0.105 s before the addition.
Its excess-current steady bias is 60*FF/kP RPM: 15 A gives 300 RPM, 20 A gives 400 RPM if no
corresponding extra load consumes it. These are illustrative limits, not measured robot poles.
Actual friction, ball impacts, belt compliance, current/voltage limits and follower behavior matter.

The onboard Phoenix closed loop runs at **1 kHz**. The robot's approximately 20 ms main loop is
not its PID period, so main-loop timing alone does not justify a gain choice. See
[CTRE closed-loop requests](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/device-specific/talonfx/closed-loop-requests.html).

The existing desktop shooter simulation switches to VelocityVoltage and **omits additive FF**.
Its 0.459 V/RPS proportional baseline corresponds to about 14 A/RPS, not the real 3. The voltage
plant's back-EMF adds effective feedback too: the ideal unsaturated DC approximation is about
17.64 A/RPS. Merely setting sim kP to real kP times resistance would still omit dynamic FF and
retain additional back-EMF feedback. HAL sequence tests consequently cannot prove loaded speed
tracking or select hardware feedforward. Use independent injected-speed lifecycle tests and a
clearly labeled current-domain reference model; keep physical tuning separate.

## Candidate behavior and remaining acceptance

The focused fix preserves the measured table and existing native gain/FF settings, adds raw
normal-score entry readiness and mandatory persistent-speed recovery, and distinguishes
positive overspeed from brief negative ball-impact dips. It separates measured ballistic motion
from commanded drive shaping. Force-shoot is a held, manually aimed **1.42 m robot-center-to-hub-center**
close shot: base 1350 RPM and 12.5-degree table angle, clamped to the existing 13-degree minimum.
Existing trims, hood offset, pit/max RPM and travel guards still apply. It does not choose a
distance from untrusted odometry, automatically aim, or guarantee a goal from another distance.

The first brief opportunity on hardware should check one stationary close volley with target,
actual RPM and feedforward recorded. If target/actual disagree, first address speed/load/battery;
if they agree and it still misses, check physical hood reference and tune that measured distance.
Then verify one slow moving volley. A software guard can stop obviously bad feeding; it cannot
establish a tuned shooter without a real ball outcome. Normal scoring pose carry remains bounded at
1.5 seconds from an agreeing fix and invalidated by impact/slip/disagreement.

High nighttime exposure remains a plausible camera issue, not the complete explanation. Confirm
the active pipeline after beta16, and physically verify heading. View/reset-heading writes alliance
forward irrespective of actual orientation; pressing it while not square can corrupt global yaw,
and enabled vision does not repair it. The 2 m vision limit is innovation after seeding, not lens
range; first seeding bypasses it. Seed-worthy rejected fixes may reanchor after 1 s; it is not
guaranteed for a moving, distant single-tag case.

Workspace evidence is under `outputs/shot-control-audit-2026-10-10/` and
`outputs/shot-causal-audit-2026-10-10.md`. The CSV metrics and reference calculation are reproducible.
See [game-day checks](GAMEDAY_2026-10-10.md) for the offline deployment and controls.
