# Current Numbers autonomous routes

October 15 [deployed sideways bump update](AUTO_DEPLOYED_BUMP_2026-10-15.md): sweep autos keep
the intake out, correct position without a bump-facing yaw wait, and use a flowing second-pass
approach at the original collection depth. Initial trench stow and normal shot guards remain.

October 12 center-reach follow-up: [current deep collection](AUTO_CENTER_REACH_2026-10-12.md)
uses X7.24 m on both strips, 0.30 m closer to midfield, with a 0.40 m full-footprint buffer.
This supersedes the wider undercut geometry described in the historical sections below.


Choose the exact name in Driver Station, or select **Selected on dashboard** there and choose it
in Console. Eight distinct routes are offered. The library also advertises an inert **Do Nothing**
alias for **Do nothing**. Leave, Shoot and leave, all shallow choices and the historical 581
normal/special factories are not offered.

| Auto | What it does |
| --- | --- |
| Left deep 1-pass | Depot-side trench out, deep collection, deployed sideways bump return, moving shot after ramp clearance, 2-3.25-second aimed finish. |
| Right deep 1-pass | Mirrored outpost-side version. |
| Left deep 2-sweep | Same first pass, then the shorter second strip when enough deadline reserve remains; deployed bump crossings and moving returns. |
| Right deep 2-sweep | Mirrored outpost-side version. |
| Left trench disruptor | Same starting mark as Left deep 1-pass. Exit the trench tucked, curve toward midfield, then sweep the neutral Fuel strip with the bumpers; no collection or shooting. |
| Right trench disruptor | Same starting mark as Right deep 1-pass, mirrored curve and bumper sweep. |
| Center back-and-shoot | Center start, retreat up to 77 inches toward our wall; a newer accepted tag fix may stop the retreat earlier, then normal aimed shooting. |
| Do nothing | No drive motion; normal match-start hood/deploy homing still applies. |

## Placed start marks

Coordinates are robot center in meters; heading is the robot front, blue-origin field frame.
Red is a 180-degree rotation on the actual 16.541 by 8.069 m field.

| Route | Blue X, Y, heading | Red X, Y, heading |
| --- | --- | --- |
| Left deep, either pass count; Left trench disruptor | 4.430, 7.450, -90 degrees | 12.111, 0.619, +90 degrees |
| Right deep, either pass count; Right trench disruptor | 4.430, 0.619, +90 degrees | 12.111, 7.450, -90 degrees |
| Center back-and-shoot | 3.550, 4.0345, 180 degrees | 12.991, 4.0345, 0 degrees |

The left disruptor exits to (5.75, 7.45), curves through (6.50, 7.05) and (7.00, 6.35), then
sweeps at x7.60 toward y3.00. This is 20 cm farther toward midfield than the old x7.40 strip.
Right mirrors Y and heading; Red rotates the whole route. It uses the trench instead of a bump
crossing. Intake stays tucked throughout, and driving waits for actual tuck and stops if tuck is
lost. Its full bumper footprint must remain on our half; the authored strip retains clearance for
the tested 10 cm lateral disturbance. Coordinate this neutral-zone route with partners.

## Reading the previews

Auto Routes.html works offline. Choose an auto and Blue/Red, then inspect each numbered leg,
deployment request and gate. Blue and Red overview PNGs show every current route.
catalog.json is exported from the Java route factories by SweepPathsTest. Current runtime is the
Java PathFollower. Lines are authored waypoints; the real follower rounds turns and limits
acceleration. Center shoot can stop before the pictured maximum retreat. The second collection
pass remains conditional on deadline reserve before the 19.8-second global timeout.

Existing caps remain 3.4 m/s through the trench, 3.2 m/s on open strips and 3.0 m/s over the bump,
with slower tight turns and a separate 0.75 m/s scoring translation cap. Actual speed depends on
acceleration, clearance, yaw, motor load and traction. Disruptor travel is bounded at 12 seconds,
plus its bounded tuck wait; cleanup restores idle power and neutral drive.

Collection routes use repaired CAN50/CAN31 together on S4, default deployment reach, two-second boost and bounded
stall recovery. Teleop stick-click reach does not carry into auto. Shot settings and existing
auto readiness are preserved. Pre-match diagnostics remain advisory and never gate enable.

The final two-sweep volley uses the actual time remaining after travel instead of a fixed 0.9-second
cap. It ends early when the hopper reports clear, and leaves 0.35 second for cooperative command
cleanup before the independent 19.8-second routine timeout. The first finish retains its 0.6-second
bound. Moving-shot yaw releases the old path heading while aim is unavailable; shot readiness gates
remain active.

Software checks cover catalog agreement, mirrored route geometry, timing, tuck gates, disturbance
clearance and cleanup. Hardware must establish ball capture, jam clearance, bump traction and shot
accuracy. Confirm the disabled deploy's verified commit before relying on a new route.

Offline camera tools use the confirmed rear camera at 10.58.5.13. NetworkTables name, mount
calibration and on-device exposure remain unchanged.


## Alliance 7 midfield coordination

The existing Left/Right deep 2-sweep choices now keep both collection strips on
our side of midfield. Deep 1-pass uses the same corrected first strip. Names and
trench starting marks stay the same; no additional chooser options are added.
Blue robot-center collection X is 7.00 m, with square 90-degree intake headings;
Red uses the 180-degree field mirror. First strip length is 2.00 m, second 1.20 m.
Second alignment is at Blue (6.55, 5.464); returns move hubward before turning.

Torbots sweeps left trench to right trench near midfield X8.2705 m. The authored
Numbers outline reserves a nominal 1.4 m-wide corridor centered on that line.
Actual partner width, drift and collision disturbances are unmeasured; coordinate
their line. These shallower strips collect the outer edge of untouched Fuel and
balls disrupted toward us, rather than the whole original deeper pile.

Intake OUT/collection is requested at the existing earliest safe exit markers:
Blue X5.75 after the first trench and X6.15 after the second outbound bump. The
rollers start immediately during extension, with no full-out or internal staging
wait, and stay collecting until explicit STOP/STOW on each return. Bump clearance,
shot readiness, second-pass admission and final-volley deadline remain enforced.


## Fast existing deep-route execution

The first pass no longer drives to Blue X8.65 and turns to -130 degrees: its
square collection strip starts at X7.00. The already-square first approach
cap remains 2.2 m/s, with 3.4 m/s trench travel and 3.2 m/s collection. Physical
bump travel retains 3.0 m/s and the bounded 3.5 m/s incline recovery; raising
the authored cap alone would start endpoint braking while still on the ramp.

OUT and roller collection overlap driving from the established safe exit
markers. Rollers immediately receive the bounded saved collection request,
with no open-loop ramp or full-extension wait. Return stow and shooter warm-up
also overlap driving. Existing jam recovery, pulley-protection current limits,
shot table, RPM trims and hood tuning remain unchanged.

After full-body bump clearance, the 100 ms level-confirmation period continues
bounded forward follower motion instead of commanding an unconditional stop.
It cannot create movement from a zero/reverse follower request, revive expired
recovery, or allow feeding/completion before level confirmation. Fresh IMU,
alignment, lane and intake-clearance protections still apply. Simulation
validates planned timing and commands, not an opponent race or actual loaded
traction. Match setup must still use the correct alliance and trench mark.
