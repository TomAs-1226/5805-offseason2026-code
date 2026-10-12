# Numbers auto bump recovery - October 11

Prepared after the event. The robot is offline for maintenance; this update is not deployed and the latest failed run has not been retrieved. The last independently read clean robot commit is d22a76d.

October 12: [parallel collection and return](AUTO_PARALLEL_RETURN_2026-10-12.md) adds earlier prespin, fewer return scheduler handovers and valid-empty volley completion.

## What changed

Custom non-shooting autonomous paths now send cached Phoenix native wheel-velocity requests in the absolute Blue field frame. Before, `SwerveSubsystem.driveFieldAbsolute` sent open-loop voltage, so the nominal speed did not provide wheel-speed feedback under ramp load. Existing drive gains, supply/stator/slip limits, authored acceleration, path heading gates, and Pigeon freshness requirements remain. Shooting and zero/cleanup requests retain their existing behavior.

Return alignment begins on clear floor before the final bump entry. The deployed rotational footprint must first clear the partner corridor; the same physical carriage clearance and square-entry gate still apply. The nominal bump cap remains 3.0 m/s, with bounded fresh-incline assistance up to 3.5 m/s. A 3.2 m/s candidate with a longer braking endpoint failed the complete second-cycle reserve, so it was not retained.

While already crossing inside the original 0.10 m safe lane, a small lateral correction pulls toward the lane center. It is capped at 0.20 m/s and shares the current total-speed budget, including restart after a stop. It does not authorize an off-lane crossing or bypass stale IMU, alignment, carriage, or timeout guards. `Numbers/Auto/BumpStatus` now reports the active stop reason rather than an indistinguishable zero request.

Both deep collection strips are at canonical Blue X=6.94 m. Their first and second far corners shed outward speed before turning; the collection portions retain their downstream speed. Full deployed footprint, partial placed-Fuel contact, both alliances, the 9.3 s complete second-pass reserve, and the 19.8 s deadline remain asserted. These routes collect on our side of the partner corridor, not the entire center Fuel pile.

The preceding c72b88f update is included: a bounded paired carriage release-and-retry during actual stow, scoring floor/feeder requests of 10.5 V, and below-target shooter recovery assist of 5 A/RPS capped at 18 A. Shot tables, saved RPM/hood tuning, speed-readiness gates, and native current limits are unchanged. Cold flywheel acceleration that is already current-limited cannot improve merely by adding assist.

## Faster entry run-up

After the actual square entry gate and the straight segment's entry position/progress, the ramp controller now permits one 0.60 s run-up. Command acceleration rises from 3.5 to 5.0 m/s², capped at the existing 3.5 m/s limit. It needs fresh level IMU data, valid partial carriage clearance, the existing safe lane, square heading and a positive authored forward request. It cannot start before the gate, on an unexpected incline outside the mapped ramp, or while the author asks to stop/reverse.

The last valid approach request carries onto a detected physical incline so the speed target does not drop exactly at wheel contact. Timeout or cancellation spends the one-shot budget. Flat-ground handoff returns at ordinary acceleration/deceleration; after whole-body clearance, the next turn and collection marker belong to the follower. `BumpRunUp` reports active approach control; `PhysicalBumpCrossing` continues to distinguish a physically latched incline. Feeding stays blocked during the approach.

Neither the authored 3.0 m/s traversal cap, 2.10 m return endpoint, current limits, two-pass reserve nor shot tuning changes. Actual acceleration, traction and loaded entry speed need measurement after maintenance.

## First robot session after maintenance

1. With the robot powered off, confirm the carriage can retract freely and both intake roller pulleys/transmission are sound.
2. Connect Driver Station, keep the robot disabled, and use the local field kit's guarded deployment or `python tools/deploy.py --offline` from this checkout. Verify the reported commit matches the prepared build.
3. Preserve wheel, hood, intake and camera calibration. Confirm saved tuning is applied; agitation should still read 0.65 s, ManualScoreRpm should be 0 before normal operation.
4. Run one controlled return crossing with the chosen alliance/start mark. Observe physical carriage clearance and whether it remains square; stop if the hardware binds. Record commanded versus measured wheel speed and battery voltage.
5. Inspect `Numbers/Auto/BumpStatus`, HoldingAtGate, IntakeBumpReady, heading error, physical inclination, pose Y, and PowerManager ApplyFailures/LastFailure. The Applied state name alone does not prove a current-limit write succeeded.
6. Check a short loaded volley and then the two-pass routine. Native simulations verify software requests, sequencing and time bounds; physical bump traction, battery sag, intake release effectiveness and loaded shot accuracy still need robot observations.

The system/pre-match checks remain advisory and never block robot loading or Driver Station enable. The existing disabled-only deploy and mechanism protections remain active.
