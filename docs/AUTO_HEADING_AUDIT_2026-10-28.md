# Selectable auto heading audit — 2026-10-28

## Scope and finding

The source audit found no additional production heading error in the eight autos currently
selectable in Driver Station. Older Team 581 routines named normal, special, shallows and Leave are
not exposed here. Heading values below describe the robot-front direction (intake side) in the
Blue-field frame; Red applies the 180° routine-coordinate rotation once. Do not apply another
operator-side alliance flip.

| Selectable auto | Blue heading | Red heading | Heading intent |
|---|---:|---:|---|
| Do nothing | retain current | retain current | No heading reset or motion |
| Center back-and-shoot | 180° | 0° | Rear toward hub on retreat; qualified aiming takes over when pose is valid |
| Left deep 1-pass | -90° | +90° | Start heading; coarse hub-return heading is +150° / -30° |
| Left deep 2-sweep | -90° | +90° | Start heading; coarse hub-return heading is +150° / -30° |
| Right deep 1-pass | +90° | -90° | Start heading; coarse hub-return heading is -150° / +30° |
| Right deep 2-sweep | +90° | -90° | Start heading; coarse hub-return heading is -150° / +30° |
| Left trench disruptor | -90° | +90° | Hold through the curve; does not shoot |
| Right trench disruptor | +90° | -90° | Hold through the curve; does not shoot |

These are fixed field-coordinate route headings, not the shot solution. When pose is validated,
qualified aiming computes the current hub/lead target dynamically and takes over; the table's coarse
return heading is not used as a fixed shot angle. Both disruptors retain their route heading and do
not enter the shooting path. The shared startup/auto handoff fix in `aa952b6` applies to all four
Deep choices.

## Verification status

Source review found no other production heading correction to make. All 47 focused tests passed,
with zero failures or errors, and offline assembly succeeded (Gradle exit 0). Checks cover:

- The real Console chooser bridge and Driver Station start metadata for all seven placed autos on
  both alliances, changing alliance on the same chooser instance. Both inert fallback names have no
  start pose that could reset heading.
- Actual one-pass and nested two-pass plans, including fresh-pose and no-fix branches, with the
  rear facing the correct hub within 5° at each return endpoint; center-retreat geometry with
  ±0.05 m starting-position offsets; and both disruptors' fixed travel headings.
- Thirty-two actual native module-target requests across eight start/shot headings, both alliances
  and both turn directions, checking field X/Y and rotation sign. Existing aimed-drive and startup
  checks also pass. This verifies native request mapping, not physical tracking or traction.

Evidence is `all-auto-headings-2026-10-28.log` in this chat's Codex workspace. Runtime code, shot
calibration and autonomous timing were unchanged by this audit. This was a focused test run,
not the full repository suite.

## Shop check

The robot is offline; last deployed code remains `685f5f4`. Do not infer a hardware result or change
mounts, calibration or tuning from this source audit. After a disabled deployment is authorized:

1. Confirm stock field tags are visible at their expected positions (the three stock maps were
   restored and read back on October 27).
2. Verify startup heading bootstrap and guarded same-OS restart behavior, then confirm driver stick
   direction matches the displayed robot-front direction.
3. With a clear field and loaded fuel, check the Center retreat and both Red Deep Right returns,
   including shot direction after the bump; record headings, target/aim eligibility, drive response
   and actual balls scored. Simulation cannot qualify physical aiming or loaded scoring.

Do not guess the old field frame on the first upgrade. Establish heading with independent MT1 while
disabled or a known selected-autostart/driver-reset reference; later guarded same-OS restarts use the
one-shot target-matched checkpoint documented in the [handoff](HANDOFF.md).
