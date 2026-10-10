# Five-minute practice slot

The software table uses horizontal **robot-center to hub-center** distance. Do not subtract the
rear shooter offset. A camera's average tag distance is not hub range. The tool converts fresh
Limelight Blue-origin robot poses into center-to-hub distances for the selected alliance.

Before entering the slot, connect DS disabled, fresh battery, rear camera facing mapped 3D tags,
correct alliance, and verified hood zero. Launch Desktop > Numbers Field Kit > **ShotTuning.cmd**,
or StartFieldKit.cmd > **15**. This requires the robot LAN, no Internet or AI.

The simple menu is **1 Set RPM**, **2 Test three balls**, **3 Table mode**,
**4 Save successful measured RPM**, **5 Restore original baseline**, **0 Exit**.
You can also type a target such as `1400` directly. Menu 2 asks for tape distance in inches.
After menu 4 or 5, stay disabled until **SAVED TO ROBOT** appears. The tool checks the robot's
save status; confirmed points apply in auto and SOTF and survive reboot. Menu 4 accepts measured
center-to-hub distances from 1 to 6 m, including 77 in. Record a volley with 2 and mark it **made** first;
the successful commanded RPM is captured from that volley, including when table mode already works.
Up to four points interpolate across their measured span. Original table knots remain outside it.
Nearby retests update the same point. Trims apply once; saving does not reset the other settings.
Use normal RT for these points. Fixed-distance force shots cannot calibrate the normal table.
Points are also recorded in `recordings/shot-tuning/saved-points.jsonl`. Stationary tuning
does not measure the moving-shot time of flight.
Connect DS in disabled Teleop first; if DS is absent the tool waits without changing anything.
The command examples below remain available as shortcuts.

1. **0:00–0:45:** Place robot center **1.42 m / 55.9 in** from hub center. Enter `d 55.9in`.
   Compare fresh MT1/MT2 and fused range to the tape; do not fit RPM to a wrong pose.
2. **0:45–2:15:** Enter `v`, then enable teleop, hold RT for three balls, release and disable.
   The tool records without keyboard input while enabled. Enter the outcome when disabled.
   If actual RPM tracks target and aim/hood are correct: high -> reduce commanded RPM by about
   **25–40 RPM**; short -> increase by the same amount. Enter `rpm 1325` (example), then `v`.
   Manual RPM is the exact shooter/drum target, not steel-flywheel RPM; RPM / 60 = RPS.
   Loaded RPM error is reported after disable. Aiming/feed failures need correction, not an RPM increase.
3. **2:15–4:15:** Move to **4.92 m / 193.7 in** if space permits, enter its measured distance,
   repeat a stationary three-ball volley and adjust RPM. Keep hood offset unchanged initially.
4. **4:15–5:00:** After a good volley marked **made**, press **4** at its measured distance.
   Stay disabled until **SAVED TO ROBOT** appears. This saves a table point and turns manual RPM off.
   Existing `near 0.98` / `far 1.03` shortcuts still adjust endpoint multipliers.
   `score 1` removes the October 10 scoring-only reduction; its default is `1555/1560`
   (about 5 RPM lower at 1560 RPM). This multiplier applies to normal scoring, auto and SOTF,
   independently of shuttling. Saved measured points account for it once, and it survives reboot.
   Retest table mode, disable, confirm
   `Numbers/Tuning/SavePending=false`, `Numbers/Tuning/Error` empty, and `ManualScoreRpm=0`.

`off` restores the table with current trims. **`restore` returns the original saved trims and
hood offset, clears the four measured points, and turns manual RPM off.** `q` exits with manual RPM off. Direct RPM resets to zero
on robot boot and when autonomous runs; auto always uses table mode. Re-check zero before a
teleop-only match. RPM changes preserve held shooting, hood limits, pose and speed readiness.
The initial table/gains remain in source; this kit edits only the declared tuning entries.
The tuner refuses to record or save against a different alliance than Driver Station.

If the camera/heading cannot be verified within the slot, stop normal calibration. Held D-pad
right is the manually aimed 1.42 m close-shot preset and retains mechanism readiness. It is
not a substitute for validating normal aiming or a shot from an arbitrary distance.

On this DS laptop, **disable before typing** (Space is global E-stop). During `v`, the tool only
reads telemetry until you disable. Files save under the source repo `recordings/shot-tuning/`.
