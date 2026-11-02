# Startup vision and auto / transport throughput — 2026-10-26

This is an **offline source candidate** for the SoCal alpha-7 branch. It has not been deployed or physically qualified. The robot was reported offline while this work was prepared.

## Candidate changes

- Startup localization is explicitly configured and regression-tested to seed from vision while the robot is disabled and detached from Driver Station. `/Catalyst/Numbers/Vision/StartupSeeded` and `AcquiringInitialPose` expose whether the startup seed has completed. The existing scheduler runs during disabled/no-DS operation; seeding does not require enabling or hood homing. This verifies the existing startup behavior rather than introducing another scheduler owner.
- Auto raises trench speed 3.4→4.0 m/s, sweep speed 3.2→3.6 m/s, nominal bump speed 3.0→3.4 m/s and guarded loaded-bump speed 3.5→4.2 m/s. Flat run-up acceleration is 7 m/s² and inclined crossing acceleration is 5 m/s². General path acceleration remains 3.5 m/s² and planned deceleration is 4.0 m/s², within the existing 4 m/s² geometry plan. At nominal bump speed, the calculated braking distance is 1.445 m (`3.4²/(2×4)`), below the previous 1.5 m (`3.0²/(2×3)`); this nominal pace does not increase stopping distance. The higher loaded request is limited to the guarded crossing/run-up. The existing 0.6 s run-up, 2 s crossing bound, 1 s recovery, and 19.8 s auto limit remain. Existing lane, bumper-footprint, gyro and navigation guards remain, and intake stays extended during sideways crossings.
- Faster incoming motion shortens the moving volley. The second stationary finish allowance increases 0.9→1.1 s, and the admission reserve increases 9.3→9.5 s. The combined-volley minimum remains 1.5 s; shallow-route clearance and combined-volley tests are unchanged.
- Shooting transport defaults increase floor output from 10.5 to 11.5 V and indexer output from 10.5 to 11.0 V. The plain NetworkTables keys `/Catalyst/Numbers/Hopper/FloorShootVolts` and `/Catalyst/Numbers/Hopper/IndexerShootVolts` are bounded to 8–12 V, included in the existing saved tuning flow, and apply during scoring states. The Console's existing generic tune group, `Intake and hopper (saved on disable)`, will display the two sliders after the robot software is deployed. Shot RPM, hood, feed readiness, staging/eject/idle outputs and motor current limits are unchanged.

The nominal 2-inch radius is already correct. This candidate does not change it.

## Verification state

Validation: 216 targeted checks pass across the broad run and focused timing recheck; offline assembly succeeds. These cover startup acquisition without DS/enable, three-camera pose continuity, native Blue/Red two-pass autos, route clearance, bump fault handling, combined volley time, feed readiness, actual native transport requests and disabled-only tuning persistence/reload. The final timing recheck passed all 34 AutoRoutines tests after updating expectations for the longer second finish and tightening the first-volley reserve assertion. No physical-clearance, minimum-volley or fault-stop assertion was relaxed. Independent code review passed. The complete repository suite was not rerun.

The startup regression uses only `robot.periodic()` and no manual `vision.periodic()` call. The source candidate is not deployed or physically qualified. Exact local test logs and aggregated results are in the chat workspace as `startup-auto-throughput-*-2026-10-26.log` and `startup-auto-throughput-checks-2026-10-26.json`.

## Shop checks after deployment

Keep the robot disabled during deployment and initial inspection. Then verify:

1. While disabled and before DS attachment or enable, confirm a fresh vision pose seeds startup, `/Catalyst/Numbers/Vision/StartupSeeded` becomes true, and `AcquiringInitialPose` clears. Check both alliances and reject stale/invalid camera data.
2. In disabled tuning, inspect the two hopper sliders and saved values. Change values only within 8–12 V, disable to save, restart, and confirm reload. Check the applied voltage telemetry while scoring; keep shot readiness and the held-button shooting rule intact.
3. With the robot secured and then on a clear practice field, test floor/indexer feed with real balls, checking for jams, missed staging, current-limit events and consistent arrival at the shooter. Stop if transport is unstable.
4. Validate auto geometry and response at low risk first: clear lanes, bumper footprint, gyro/navigation health, trench clearance, sideways intake position, bump run-up/crossing/recovery bounds and end-of-auto timing. Confirm stopping distance and tilt recovery at each speed increase before full-speed runs.

Treat simulated geometry/timing checks as model evidence only. Actual traction, loaded ball flow, mechanism wear, bump behavior and competition readiness require robot testing. Restore the known field map when the robot is available; the temporary practice map is still pending restoration, while the 32-tag welded map was verified unchanged. Do not describe the map as restored until checked on the robot.
