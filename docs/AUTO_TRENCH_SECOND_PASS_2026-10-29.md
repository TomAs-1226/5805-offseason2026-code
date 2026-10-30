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
