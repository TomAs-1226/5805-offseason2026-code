# Numbers camera field guide

Run `StartFieldKit.cmd` in the Desktop **Numbers Field Kit** folder. Internet and AI are not needed; preflight, camera viewing, and capture use the robot's local network. Keep the Driver Station disabled while entering measurements. Capture is read-only and never enables or actuates the robot.

For the short operator flow, start with [FIELD_QUICKSTART.md](FIELD_QUICKSTART.md). This page has the detailed coordinate, camera-mount, and troubleshooting notes.

## Menu: what to do

1. **Local kit check** validates Python, the cached field map, and local paths; no robot connection.
2. **Advisory preflight** reads robot/camera/deploy state. Findings are advisory and never block field loading or enable.
3. **Open Console** shows live telemetry.
4. **Open camera web UI** opens `http://10.58.5.11:5801` (stream: `http://10.58.5.11:5800`). Verify `limelight-shooter`, pipeline 0, Classic36h11, 165.1 mm, Full 3D, and a live tag. These are the last recorded settings; check the camera. Robot code rewrites its compiled mount and can overwrite a UI edit.
5. **Tag stand-off calculator** takes tag ID, meters from the tag front plane to robot center, and lateral meters along tag-local +Y. It converts the cached field-center map to a robot-center point in WPILib Blue-origin coordinates.
6. **Capture known pose** takes measured robot-center X/Y, physical heading, and a label, then confirms disabled/stationary state. It captures 5 seconds by default and stops on enable, E-stop, disconnect, or unknown DS state. Fewer than 10 fresh tag-visible samples is incomplete. The NT guard requires a currently published ControlWord and a live connection; it does not verify ControlWord timestamp age.
7. **Analyze captures** works offline. Enter analyzes the current session in today's folder. Use a new session name whenever the field, field map, camera mount, or measurement setup changes; choose another explicit folder to analyze older captures. It reports MT1 and MT2 separately and saves `analysis.json` in that session folder.
8. **Enter measured camera mount** previews the source conversion. Type `APPLY` only after checking physical measurements; it changes only local `Constants.Vision.SHOOTER`.
9. **Offline build** runs `devtools gradle` in offline mode for package/build/release assembly. Check the fresh exit status.
10. **Guarded offline deploy** restarts the robot. Use after a successful build and disabled confirmation; it calls the existing guarded deploy and cannot enable the robot.
11. **Open field guide** opens this page.
12. **Open saved measurements** opens the capture folder.

Press **H** for the short field checklist. Distance prompts accept suffixes `in`, `ft`, `cm`, `mm`, or `m`; bare numbers mean meters. Angle prompts use degrees. Capture and analysis print position errors/jitter in centimeters and heading errors/jitter in degrees, with practical targets and suggested next checks. Full raw data remains in the saved JSON files.

Exit with **0**. The menu's command equivalents are `python tools/field_calibration.py doctor`, `tag --id 10 --normal <meters> --left <meters>`, `capture --x <meters> --y <meters> --yaw <degrees> --label <name> --session <name>`, `analyze`, and `set-mount --x <meters> --y <meters> --z <meters> --roll <degrees> --pitch <degrees> --yaw <degrees>`. Capture records go under `recordings/field-calibration/<date>/<session>/`. `set-mount` previews unless `--apply` is supplied; use the menu confirmation when possible.

## Tag and robot coordinates

Use **WPILib Blue-origin field coordinates for both alliances**. Measure the center of the robot footprint, not a bumper. Heading is the robot's physical front direction: +X is 0°, counter-clockwise is positive. Do not mirror coordinates because the Driver Station says Red.

The calculator uses cached `FRC2026_WELDED.fmap` transforms (field-center origin) and converts to Blue origin. Tag 10's nominal map pose is center **X 12.5191774 m, Y 4.0346376 m, Z 1.12395 m, yaw 0°**. That is a map example, **not proof the printed marker or event installation matches**. Measure tag center, height, ID, size, and face direction. Report event-field/map mismatch to staff. Only adjust our practice frame; never move the camera to hide an event-tag placement error or edit the map blindly.

Verify the event uses the welded layout and the camera has the matching map before using the calculator. The saved map hash identifies the laptop file, not the camera's uploaded map. If the event uses another layout, use independently measured Blue-origin coordinates for capture; do not use the welded calculator as a reference.

For each capture, measure the robot center and heading in the Blue frame. Keep a mapped tag visible within 3 m. The rear camera sees only the faces it points toward. Aim for three or more stable positions/headings that preserve visibility; do **not** rotate 90° or 180° just to satisfy a fit. Use other correctly mapped faces/tags if available, or let the tool report that a fit is skipped.

## Mount and result checks

The borrowed starting estimate from Team 581, not physically verified on this robot, is measured from robot center to lens in robot NWU coordinates:

| Camera | X forward | Y left | Z up | Roll | Pitch | Yaw |
|---|---:|---:|---:|---:|---:|---:|
| Shooter Limelight | -0.32100012 m | +0.00000508 m | 0.4103624 m | 0° | -20° | 180° |

This is the starting transform translated from Team 581's rear camera. The Classic Limelight UI uses Y-right and up-positive pitch, so the same pose appears as Y-right -0.00000508 m and pitch +20°. Those opposite signs are expected. The menu asks for **X, Y, Z in meters, then roll, pitch, yaw in degrees**; X forward, Y left, Z up. Tilt upward means negative pitch. The tool converts these NWU values into the source's `from581(forwardIn, rightIn, upIn, pitchUpDeg, yawDeg, rollDeg)` order and edits only the shooter camera.

Check the independently measured lens position and direction before changing this tuple. Use several known positions and compare raw MegaTag1 (`botpose_wpiblue`) with the measured center/heading. MegaTag2 (`botpose_orb_wpiblue`) also uses the robot's gyro yaw, so it cannot independently prove the yaw input. If MT1 is plausible but MT2 is wrong, check gyro/yaw feed first. The analyzer may report a **planar diagnostic only** when it has at least three stable MT1 captures with enough heading spread; it is not a full six-axis camera calibration and never applies a correction. If the rear camera cannot see the tag at diverse headings, a fit can be skipped. Do not force views the camera cannot see.

Use measurements to isolate causes before editing:

- Wrong tag position, height, orientation, ID, or size is a map/installation issue. For an event field, tell staff.
- A camera mount change requires a direct mechanical measurement from the robot center to the lens and its axes.
- Errors that vary with angle or distance can come from glare, blur, tag damage, partial occlusion, or intrinsics. Fix the image/tag conditions and repeat; do not add a blanket pose offset.
- A single point cannot separate a tag-map error from a camera-mount error. Do not accept a guessed fit or manually reseed through NetworkTables. Numbers may reset translation from a single-tag vision pose while enabled; heading is updated only while disabled. This kit never writes a pose or triggers reseeding, and its own capture remains disabled-only.
- `TRUSTED` is a software agreement/freshness label, not proof that the physical tag location or camera mount is correct. Compare to your tape measurements.

For the protocol details, see Limelight's official [NetworkTables API](https://docs.limelightvision.io/docs/docs-limelight/apis/complete-networktables-api) and [MegaTag2 robot localization guide](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization-megatag2).

## Before build or deploy

- Menu 8's preview is local only. After `APPLY`, inspect the `Constants.java` diff. Menu 9 builds offline; menu 10 deploys only while disabled and restarts the robot.
- The intake's power-on zero is unresolved: a fresh zero-count controller still means the original fully-in position. Do not call the bumper-flush 2.5-inch-out point its zero. Confirm the reference before asking the intake to move.
- Source agitation is 2.4 seconds, but the robot's saved tuning still says 2.7 seconds. Update the saved value while disabled, then confirm the 7.5-inch stow endpoint and near-speed sweep on hardware.
- Stop any run recorder after the planned capture; do not leave a background recorder running into match day. Never type on the Driver Station laptop while enabled: the 2027 Driver Station treats space as E-stop even when another window has focus.

The Limelight's official [Limelight 4 quick-start](https://docs.limelightvision.io/docs/docs-limelight/getting-started/limelight-4) covers local web access and pipeline configuration. This guide's robot coordinates and workflow come from the Numbers code and shop handoff.
