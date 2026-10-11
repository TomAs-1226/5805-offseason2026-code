# Current Numbers autonomous routes

This is the deep-only catalog. Choose the exact name in Driver Station, or select **Selected on
dashboard** there and choose it in Console. The library also advertises an inert **Do Nothing** alias
for **Do nothing**. No shallow route or old 581 normal/special route is offered.

| Auto | What it does |
| --- | --- |
| Left deep 1-pass | Depot-side trench out, deeper first collection, tucked square bump return, moving shot after ramp clearance, 2-3.25-second aimed finish. |
| Right deep 1-pass | Mirrored outpost-side version of the above. |
| Left deep 2-sweep | Same deep first pass, then the shorter second strip when enough deadline reserve remains; tucked bump crossings and moving returns. |
| Right deep 2-sweep | Mirrored outpost-side version of the above. |
| Middle disruptor | Its own center start, tuck, square backward bump crossing, curved entry and bumper sweep across the neutral Fuel strip; no intake collection or shooting. |
| Center back-and-shoot | Center start, retreat up to 77 inches toward our wall; a newer accepted tag fix may stop the retreat earlier, then normal aimed shooting. |
| Shoot and leave | Aimed preload from the actual placed pose, then 1.5 m forward relative to that pose. |
| Leave | 1.5 m forward relative to the actual placed pose, then X-brake. |
| Do nothing | No drive motion; normal match-start hood/deploy homing still applies. |

## Placed start marks

Coordinates are robot center in meters, heading is the robot front, blue-origin field frame.
Red is a 180-degree rotation on the actual 16.541 by 8.069 m field, not a reflection of X alone.

| Route | Blue X, Y, heading | Red X, Y, heading |
| --- | --- | --- |
| Left deep, either pass count | 4.430, 7.450, -90 degrees | 12.111, 0.619, +90 degrees |
| Right deep, either pass count | 4.430, 0.619, +90 degrees | 12.111, 7.450, -90 degrees |
| Center back-and-shoot | 3.550, 4.0345, 180 degrees | 12.991, 4.0345, 0 degrees |
| Middle disruptor | 3.250, 4.0345, 180 degrees | 13.291, 4.0345, 0 degrees |

Middle disruptor uses a different center mark: 0.30 m farther toward our wall than center shoot.
Leave/Shoot and leave have no authored absolute mark. Their previews use robot-relative coordinates.

## Reading the previews

Auto Routes.html works offline. Choose an auto and Blue/Red, then inspect each numbered leg,
deployment request and gate. Blue and Red overview PNGs show the whole catalog at once.
catalog.json is exported from the Java route factories by SweepPathsTest; the renderer does not
recreate coordinates from stale PathPlanner files. Current runtime is the Java PathFollower.
The colored lines are authored waypoints; the real follower rounds turns and limits acceleration.
Center shoot can stop before its pictured maximum retreat. Relative routes do not have a fixed
field position. The second pass is admitted only with the existing reserve before 19.8 seconds.

Current travel caps are 3.4 m/s through the trench, 3.2 m/s on open collection strips and 3.0 m/s
over the bump, with slower tight turns and a separate 0.75 m/s scoring translation cap. Actual
speed depends on acceleration, clearance, yaw, motor load and available traction.

All collection routes use the right-only CAN31 roller, default deployment reach, two-second boost
and bounded stall recovery. The teleop stick-click reach does not carry into autonomous collection.
Tuck/heading gates remain active. Shot settings and normal shot readiness are preserved.

## Historical reference and verification

Numbers commit 2359b92 ("sweep is a swoop") supplied the old curved side sweep reference.
Its -55/-90/-125/-150-degree arc informed the comparison; no previous center disruptor
was found in the reviewed history or old Desktop checkout 0f2bbf1. The current validated disruptor route remains
square over the bump and keeps its full tucked footprint on our half through the neutral sweep.

Software tests cover catalog agreement, both-alliance geometry, bounded route timing, command
cleanup, tuck gating, intake recovery, drive reversal, multi-tag selection and pose-carry guards.
They cannot establish physical bump traction, ball capture, shot accuracy or pulley condition.
Confirm the disabled deploy's verified commit and physically check those items before relying on
a new route. Pre-match diagnostics remain advisory and do not gate loading or enable.

Offline camera UI/preflight defaults use the confirmed rear camera at 10.58.5.13.
Its NetworkTables name, mount calibration and on-device exposure are unchanged.
