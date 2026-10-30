# Volley overspeed candidate, October 29

The reported run was Red Deep Right two-pass: early first-volley balls scored, later first-volley
and second-volley balls went long. The new NI-profile logs stopped during idle because the root
filesystem was full, so that exact run's ballistic outcome cannot be reconstructed.

An older, captured `11973e5` auto volley at 632.48–634.84 robot seconds shows a real tracking defect:
requested speed stays about 1552–1555 RPM and range 2.847–2.897 m, but measured error spans
-195 to +129 RPM. Early-half median error is -47 RPM, late-half median is +24 RPM. Hood angle
remains about 23.9 degrees and chassis speed is negligible. Other captured volleys also swing
above target. This supports a load-recovery contributor; it does not prove the missing run's cause.

The driver subsequently clarified that teleop shots work. The final correction is **auto-only**:
feeder-current compensation retains full assist at/below target and fades it to zero by +50 RPM
only during autonomous. Auto scoring's upper speed window also uses the existing +50 RPM entry
limit; the -100 RPM impact allowance remains. Teleop retains its original compensation and speed
windows. Native velocity gains,
current limits, shot tables, saved calibration, hood targets and route geometry are unchanged.
Requested/applied feedforward and an overspeed-limited flag remain visible in telemetry.

Four closed logs were copied and checked by complete size/SHA-256 before remote removal, freeing
655,833,243 bytes. Active logs were preserved. The cleanup timer was missing after the OS update;
its reinstatement remains a separate maintenance task. Local evidence is under
`outputs/overshoot-2026-10-29/` (ignored by Git).

Offline assembly passes. No test suite was run. A loaded volley with live recording is still
required to check tracking, throughput and shot outcome; no simulated or physical accuracy pass
is claimed for this candidate.

The final auto revision also requires an accepted mapped-tag position during the current auto,
no older than the existing 1.5-second carry window, before normal scoring feeds. It accepts any
mapped tag on any camera through the native vision sink; an independent inertial warning does
not veto that camera acquisition. Prespin/aim and path motion can still use wheel/gyro odometry.
Teleop is unaffected. Only the second return endpoint moves 0.25 m homeward (Blue X 2.10 to
1.85 m, alliance mirrored on Red), farther from the hub and ramp. The first stop is unchanged.
