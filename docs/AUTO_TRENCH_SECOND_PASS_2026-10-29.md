# Two-pass route revision - October 29

This source candidate follows the shop report that the first return still hesitated. The last
confirmed physical deployment before this revision was `dc51b8b`. This route revision has not
run on hardware. Thomas requested that further checks be skipped; no new passing-test result
is claimed. The existing 19.8-second deadline and 9.5-second second-cycle reserve remain in code;
the reserve is not yet qualified for the new trench route or a physically loaded volley.

## Planned sequence

1. First departure retains its placed trench start and collection strip. The open bump return
   retains collection yaw and deployed intake; it does not wait for a turn to face the ramp.
   Once physically clear and level, qualified normal SOTF may aim/feed while finishing the return.
2. Stop at the return endpoint and finish the first volley. Its requested stationary window is
   1.2 to 3.25 seconds, bounded by the remaining second-cycle reserve. All normal RPM/hood/aim,
   localization and physical-clearance gates still apply; elapsed time cannot prove all balls fired.
3. When admitted, pass two requests full stow while driving toward the trench. On Blue Left its
   approach runs from (2.10, 5.464) to the gated (3.30, 7.45) at -90 degrees, then through the opening
   to (5.75, 7.45). Intake deployment and rollers start at that fully clear exit marker. The gate
   retains full-tuck and heading requirements; a binding intake cannot be forced under the trench.
4. One diagonal runs straight to the shortened midfield collection strip at (7.30, 6.35), then
   collects inward along Y. The previous bump-out corner excursion is removed. Both localization
   branches use the same guarded trench geometry. Right routes mirror Y; Red rotates the complete
   Blue route, including headings, by 180 degrees.
5. Return over the bump with the intake out and the shooter warming up. Authored coarse path yaw
   turns the rear shooter toward its own hub immediately after the ramp; this is not qualified
   target lock. No moving-shot marker or scoring/feed request is issued during this second return,
   so it retains travel speed. At the endpoint, qualified aim and the ordinary stationary shot begin,
   using the remaining auto time with cleanup headroom.

The first moving shot and both stationary shots require real qualified localization/heading; this
change does not authorize blind wheel-odometry shots. It does not change calibration, shot tables,
CAN assignments, mechanism travel/current limits, or teleop SOTF settings. Simulated route and
heading assertions have been updated for the requested policy but were not rerun after the request
to skip checks. The next physical run must establish actual trench tuck time, two-pass timing,
first-return continuity, correct hub aim, and final stationary feed duration.

## October 29 follow-up: closer second stop and longer second collection

The copied `WPILIB_20261030_014458` run shows the first stationary shot starting around
182.49 s but departing for pass two at 182.87 s, despite a 3.25-second maximum. The final
stationary request ran from about 190.38 to 190.74 s, cycling through pose, heading and
spin-up blockers. This matches the bulk-empty-at-entry shortcut's 0.35-second confirmation.
The shortcut is removed: early completion now requires the minimum actual feeding time and
confirmed empty readings. The absolute auto deadline remains authoritative.

During bump returns, warm-up now uses the upcoming endpoint's hub distance, rather than
continually chasing the changing travel distance. This does not request feeding, raise the
hood, change shot tables or impose the scoring translation cap. Normal scoring still uses
the live qualified shot solution at the actual shooting location. No tests were run.

Following the deployed `96927e8` run, the next geometry candidate extends the deep second
collection strip from 1.20 to 1.50 m (Blue Left Y6.35 to4.85, at X7.30). It does not move the
collection strip across the existing midfield exclusion. The second return is now distinct from
the first: its stop is Blue X3.00/Y5.464 instead of X2.10. Existing full-deployed-body and level
IMU checks still control ramp clearance; X3.00 is beyond their conservative approximately X3.25
clearance boundary. The first return's endpoint and geometry stay unchanged.

The rear-shooter-to-hub bearing is calculated from this closer stop, giving approximately139
front-heading degrees on Blue Left. The path begins turning toward that bearing in the open
between the collection strip and the gated bump approach at X6.45; it keeps that same heading
through the ramp and stop. Thus the intake/front points generally toward our wall at the stop,
while the rear shooter points toward our hub. Right mirrors the path; Red rotates it180degrees.
The second stationary preview marker is updated to that same actual endpoint. Actual aiming,
pre-spin and feeding policy are handled by the runtime change; this geometry does not declare
vision lock or bypass readiness. No tests, simulation, or physical checks were run for this revision,
as requested. The longer collection and shorter return have not been timed on hardware.

## October 29 follow-up: second-trench corner clearance

The reported `0ab6d7f` run clipped the trench entry corner. The new second departure reaches
Blue Left (2.60,7.45) at -90 degrees before its original gated (3.30,7.45) approach, then runs
straight to the fully clear exit (5.75,7.45). This moves the lateral alignment/turn home-side and
provides a0.70m straight lead-in, instead of turning diagonally at the entry post. The approach
point is a flowing waypoint capped at2.2m/s, with no timed hold or additional gate. The original
entry gate still requires position alignment, sideways heading and a confirmed full intake tuck.

The physical rationale uses the existing0.864m by0.902m bumper dimensions: at the intended -90
heading the X half-width is0.451m. The alignment-point frontmost X is3.051m, well home-side of
the trench's X4.03 edge; even the tucked rectangle's approximately0.625m maximum rotational
radius remains home-side at X3.225m. These are nominal geometric margins, not measured tracking
performance. Right mirrors Y and Red rotates the full route. No field boundary, guard tolerance,
mechanism travel or current limit changes. Because the additional waypoint shifts the exit to
index3, the intake deployment marker is updated to3 in both second-departure branches. The first
pass,1.50m second collection strip, exact hub-facing return heading and X3.00 second stop remain.
No tests, build, simulation or hardware validation was run for this source revision, as requested.

## Follow-up preparation and motion continuity

The next revision replaces the cubic hook with a true clockwise semicircle, radius0.90m and
12segments. Blue Left enters eastward at(6.35,7.264), collects around the outside at(7.25,6.364),
and exits westward at(6.35,5.464) directly on the bump lane. Intake remains active throughout;
the last third blends the front heading toward150degrees before the existing straight return.
The10cm homeward inset leaves nominal deployed-intake margin within the existing partner corridor.
First-pass geometry and the shared X2.10 shooting stop are unchanged. This is authored geometry,
not measured tracking clearance or a timing guarantee. No tests were run.

See [field-tag pose versus shot targets](VISION_POSE_AND_SHOT_TARGETS.md): side cameras retain all
32stock tags, including trench tags, while scoring always targets the alliance hub center.

Following the reported `11973e5` second-volley failure, the second collection bend starts moving
homeward immediately instead of dropping another0.70m and curling back. Its X control points are
monotonic toward our wall, ending at X6.35/Y5.464; the entry gate is X6.25, followed by the original
X6.15 ramp run-up start. The authored sampled bend no longer has the previous large downward hook.
The return stop remains exactly X2.10/Y5.464/150 degrees, shared with the first volley. The first
collection/return geometry, its before-bump prespin and continuous handoff are unchanged.

The second-cycle reserve increases from the obsolete short-bump-out9.5s to a provisional11s
for trench departure, collection, return and stationary shooting. This hands over earlier when
feasible; if the first arrival is late, the routine finishes its first volley rather than admitting
a second cycle without the reserve. The19.8s global deadline stays unchanged. Without the latest
run log, ramp timeout versus deadline versus wheel-position drift remains unconfirmed. No tests
or physical validation were run, and the reserve is not a measured guarantee.

Launch prespin is subsequently withdrawn at Thomas's correction. First-pass collection no longer
requests warm-up at launch or its trench-exit marker. Its existing continuous collection-to-return
handoff starts WARMUP_SCORE before the bump approach, keeping feeding off and travel power intact.
Second-pass prespin, U-turn, shared shooting stop and all other behavior are retained.

Latest requested revision: first-pass WARMUP_SCORE is issued at autonomous launch in the batched
startup actions, with hood down and feeding off. Both returns now terminate at exactly the first
pass's original X2.10/Y5.464/150-degree Blue Left shooting pose (Right/Red transformed); the separate
second-stop X1.60 adjustment is withdrawn. Second collection appends a sampled cubic U-shaped hook,
entering along the collecting strip and exiting toward the bump, while intake/prespin stays active.
Its endpoint is reused as the return start. Identical second-departure branches can now share one
continuous collection/return follower, with no intermediate endpoint stop. Its stationary-only shot
markers remain -1 during travel; feeding is requested only at the final shooting stop. No tests run.

The next physical feedback led to a continuous first collection/return follower: it no longer
brakes to a terminal stop at the end of collection before starting another acceleration clock.
The original intake-clear marker starts collection/prespin once, and the collection-end marker
issues stop-intake/warmup/travel power without a separate driving command. Initial trench
clearance and the return's bump traversal remain separate phases of that same motion command.
Navigation holds still neutralize motion; validated resume restores collection intent.
The final stationary first-volley stop stays X2.10.

Only the second return stop moves another0.50m toward our wall, to Blue X1.60 (Red14.941).
Its pre-crossing hub heading and prespin distance are recomputed from that endpoint. An open
alignment point at(6.90,5.464) precedes its existing entry gate. Deep collection X moves from7.30
to7.35, and the second strip grows from1.50 to1.80m. All routes retain their alliance transforms.
These source changes have not been physically timed or clearance-tested; tests were skipped
at Thomas's request. Stationary volleys remain deliberate stops; collection-to-return no longer is.

The second return's close X3.00 stop was subsequently withdrawn after the physical run.
It now continues to the original X2.10 shooting stop. The early crossing heading and warm-up
distance are calculated from that restored endpoint, with Right/Red transforms retained.
The first return's earlier pre-alignment change was also withdrawn: its crossing again retains
the collection heading, then hands yaw to normal aiming after clearance.

The copied 0ab6d7f run subsequently established that the first volley used its full window but
was POSE LOST throughout: camera accepted count froze and all three camera-health rows reported
no data. Its HOT warnings were advisory; no current aim solution existed. At Thomas's request,
the autonomous return can now use conventional wheel/gyro pose after its measured full-body and
level clearance checkpoint. It requires referenced field heading, valid native odometry, finite
in-field pose/velocity and fresh native frame (35 ms) and gyro rate. The routine's absolute deadline
and mode scope bound this permission; idle clears it. Normal calculated heading, RPM, hood,
zone, hub-activity and tilt/feed gates remain. Teleop pose qualification is unchanged. This
supersedes the earlier camera-only return-shot policy; it is not a forced feed or a claim of
camera recovery. AUTO_WHEEL_GYRO telemetry identifies the fallback. No tests were run.

The first return now begins the hub-facing turn on its open approach rather than retaining
collection yaw until off the ramp. Its stationary finish asks for 1.5 to 4.0 seconds, still
bounded by the actual remaining second-pass reserve and the absolute auto deadline.
After measured full-body/level clearance, warm-up can raise the hood before stopping, using
the qualified live solution or the planned endpoint angle while acquiring pose trust. Trench
exclusion, hood travel/current limits, and all actual feeding readiness checks remain active.
Idle clears this anticipatory hood permission; it cannot carry into another routine.

Aim motion selection now prefers fresh valid native wheel/gyro data whenever existing shot
health permits aiming, rather than changing motion basis solely on camera certificate state.
Camera qualification remains a separate permission to score. This avoids unnecessary reference
resets between valid native/Physics Core sources; it does not authorize a blind or stale shot.
The newest reported no-shot run is not downloaded yet. These changes compiled without tests;
no new hardware result or guaranteed scoring is claimed.
