# Deployed, sideways bump crossings - October 15, 2026

Thomas stopped the separate VIO prototype and requested faster sweep autos with no mandatory
turn-to-face-bump or intake retraction before either pass crosses the bump.

## Behavior

- Sweep returns keep their collection heading while translating across the bump. The second
  outbound crossing retains the previous shot heading instead of first turning to 180 degrees.
- An explicit `DrivePath` deployed-bump policy makes only the detected bump-entry gate
  position-only. Translation corrects back into the authored lane while yaw corrects concurrently.
  There is no requirement to retract the intake or finish a bump-facing turn before proceeding.
- Both returns drop their crossing-only STOW request; second departure drops its STOW request and
  starts collection/deployment at waypoint zero. The initial trench departure still requests stow;
  trench/disruptor policies remain. Ordinary shooting agitation may still move the carriage.
- Ordered stop-held-intake, prespin and travel-power requests run together at return entry. Both
  passes, moving volleys, normal readiness gates, bounded final volleys and the 19.8-second overall
  stop remain. Second-pass admission still reserves time instead of promising an impossible cycle
  after a collision or a navigation fault.

## Physical bounds

The physical crossing controller accepts sideways travel without a fixed-yaw/tuck gate. It checks
the measured yaw against the full asymmetric deployed footprint and uses the maximum deployed
envelope for ramp clearance. A bad footprint or nonfinite yaw blocks ramp-directed motion;
unknown IMU, expired recovery and navigation faults retain their stops. Invalid data breaks the
continuous level-confirmation interval. The ordinary path correction and bounded ramp run-up
remain. No wheel radius, current limit, motor ID, shooter table, camera pose or Pigeon mount changed.

After full deployed-body clearance, the controller follows the authored exit vector/yaw during
its 100 ms level confirmation; it does not hold the obsolete straight ramp corridor. Feeding and
arrival stay blocked until confirmation. This avoids a second-pass handoff deadlock at the ramp exit.

The second collection approaches from above the strip instead of reversing sharply from below;
the original deep X7.24 collection depth is preserved. Bump travel remains 3.0 m/s nominal and
3.5 m/s bounded loaded request, with the post-clearance collection approach at 2.2 m/s.

The post-bump collection turn is checked with the intake out throughout. Its final geometry and
timing are exported from Java by `SweepPathsTest` into `build/autos/catalog.json`; the existing
offline route renderer consumes that file. These exports describe the source candidate.

## Validation and shop boundary

Independent review found and corrected an initial unsafe-footprint pass-through and stale level
confirmation. Regression coverage includes both sides/alliances, both returns, second departure,
no confirmed retraction, yaw error, full deployed field clearance, recovery expiry, tag/motion
guards, command cleanup and prespin without premature feeding. Exact final build/test results
are recorded below after execution.

This is an offline candidate, not deployed. The next shop test must check an actual loaded bump
crossing with the intake out, carriage/ground clearance, lateral correction, both volleys and a
second cycle. A paper route or native swerve simulation does not establish real bump traction,
ball capture or shooting accuracy.

## Executed verification

- Independent control review completed; eight deployed-fault checks and one diagonal-exit
  handoff regression supplement ten preserved legacy crossing checks.
- Full `devtools gradle -- --offline build`: 620 tests across 108 suites, 618 passing initially.
  One test had an unmirrored expectation for the new raised approach on the opposite side; the
  assertion was corrected. One duplicate Blue native auto completed both routes but recorded
  1.369 seconds SCORE against the unchanged 1.5-second assertion. Identical Blue/Red native runs
  passed; log review found repeated pose/readiness interruptions consistent with wall-clock
  simulation sensitivity. That explanation is supported, not conclusively proven.
- Final `devtools gradle -- --offline test --tests '*AutoRoutinesTest'
  --tests '*UndercutBlueLeftAutoSimTest' build`: exit 0, all 35 selected tests pass and application
  assembly succeeds. This was a focused recheck, not another clean full-suite run. No shooting
  readiness threshold or minimum feeding-duration assertion was relaxed.
- Final actual-source geometry checks pass with deployed intake, both sides/alliances and three
  shove cases. The original deep collection depth remains 7.24 m. The local graph was refreshed
  without a model call. Existing offline route HTML and both alliance PNGs were regenerated from
  the verified final Java catalog and remain labelled as authored paths, not measured robot motion.
- This candidate is saved for deployment; robot deployment has not occurred. Real loaded bump clearance and volley throughput
  require the robot; a successful simulation does not prove every ball will score.
