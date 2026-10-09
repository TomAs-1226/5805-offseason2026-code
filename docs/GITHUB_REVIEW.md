# October 8, 2026 pre-push review

Independent agents reviewed the Numbers/library and Console/devtools changes using the shared
devtools method. GitHub publication is authorized; robot access and deployment remain paused at home.

## Verified

- Numbers: `devtools test` completed successfully, 317 tests, zero failures/errors/skips.
- Library: `devtools check` had no findings; full `devtools test` build passed with 974 test cases,
  zero failures/errors and 3 skips. The 24 focused vision/mount/rumble tests also passed.
- Numbers Python helpers: 29 passed, 3 Linux-only cases skipped on Windows.
- Console: `devtools test` passed 444 frontend tests; 32 deterministic Rust tests passed.
  The existing real Driver Station session test failed because the latest external log lacks battery
  samples. It was explicitly filtered from the deterministic rerun, not counted as passing.
- A review finding in Console's MCP was fixed: malformed native or legacy control words remain
  unknown instead of becoming Disabled/Teleop or falling back to stale robot mode data. Independent
  follow-up review and its focused regressions passed.

Use sibling Catalyst source at `8fb7d6306b97f70b87255f1094e00047cff72064` on `upgrade/alpha-7`;
the Numbers README records the paired-checkout requirement. No new library version/tag is claimed.

## Intake reference to resolve at the next shop

After rebooted Talons report zero counts, `Deploy.startUp()` retains the original assumption that
the carriage is at the physical fully-in reference (REST 4.85 inches). Normal powered stow is now
7.5 inches. If power-on occurs at bumper-flush instead, the assumed zero is wrong and extension can
run into the outer stop. Confirm the actual power-on reference before intake motion; do not use
the existing fully-in zero command at the bumper-flush position. Thomas has been asked which
position will be used. This behavior has not been changed by guessing the answer.

The new operational minimum and 95%/2.4-second scoring sweep are validated in source/tests, not yet
on hardware. Update the robot's saved sweep duration from 2.7 to 2.4 seconds while disabled before
the next deployment. The separate FEED mode retains its previous timing with the new bounded
endpoint; the early sweep applies to SCORE preparation.

Full field geometry, observed shot accuracy and physical autonomous routines still require shop or
competition-field checks. The successful short moving-score test does not prove every operating mode.

No preflight/report check blocks robot startup or enable. Calibration and mechanism protections,
and the disabled-only deployment guard, remain in place. Pre-push hooks are not bypassed.

## Offline field kit

`tools/field_kit.py` provides a local terminal menu for advisory preflight, camera viewing,
disabled-only read-only captures, map-based stand-off measurements, and saved-data analysis.
Measured camera mounts can be previewed and written to local source, then built and deployed
using cached dependencies through the existing disabled-only deploy helper. It introduces no
enable action or match interlock. See `docs/FIELD_CALIBRATION.md`.

Validation: 42 Python helper cases completed with 39 passes and 3 Linux-only skips, including
eight calibration tests exercising mount conversion, frame conversion, stale/duplicate rejection,
enable/disconnect aborts, and ambiguous fit rejection. Independent agent review found and verified
fixes for changing mounts and unstable heading in the diagnostic fit. The actual Desktop launcher
passed its local check using bundled pyntcore 2026.2.2. Its menu's offline package/Systemcore build
passed, and an offline deploy dry run configured successfully with every deployment task skipped.
Preparation neither contacted nor deployed to the robot. Field calibration still requires physical
measurements and a matching field map; this does not certify camera accuracy.

The operator follow-up adds a short field checklist (menu H), distances entered in inches/feet
or metric units, and readable centimeter/degree error reports with suggested next checks.
Actual menu smoke checks verified imperial stand-off inputs and a tiny negative mount offset in
preview mode; neither changed source constants nor contacted the robot.
