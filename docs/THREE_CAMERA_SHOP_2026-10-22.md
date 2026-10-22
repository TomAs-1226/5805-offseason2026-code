# Three-camera shop preparation

This is an offline source candidate for three Limelight 4 AprilTag cameras with accelerator
modules. Thomas confirms the LEFT and RIGHT mounts match 581; check their installed geometry at
the shop. No camera was contacted, configured or flashed while preparing this candidate.
The 581 reference supplies saved `CameraConfigs.java` mount constants; it is not an exported
581 pipeline or lens calibration. Preserve the working rear calibration and verify both side cameras.

| Role | NT identity | Address | Mount source: forward/right/up inches, pitch/yaw/roll degrees |
|---|---|---|---|
| rear shooter | `limelight-shooter` | `10.58.5.13` retained | `-12.6378, -0.0002, 16.156, 20, 180, 0` |
| left | `limelight-left` | `10.58.5.12` planned | `-7.5115, -13.9087, 16.5995, 15, 90, 0` |
| right | `limelight-right` | `10.58.5.11` planned | `-7.5111, 13.9087, 16.5995, 15, -90, 0` |

The current source and field tools use rear `.13`; older October 8 handoffs describe `.11`.
Do not move the working rear camera to reconcile old notes. Identify each physical camera and
check the address inventory before assigning either side. Connect new cameras one at a time if
their factory identities collide. Use Hardware Manager for names/IPs; no undocumented network API
is scripted here. All three names and addresses must be unique. Accelerator presence/performance
and installed OS versions remain hardware facts to measure, rather than software assumptions.

## One shared localization path

`Constants.Vision.ALL` registers all three through Catalyst's existing `VisionSubsystem`.
Each camera supplies a MegaTag2 multi-tag solver pose, timestamp and uncertainty; primary tag `tid`
and `tx` never create a separate aim controller. Existing finite-pose, latency, spin, field-boundary
and distance checks still apply. Valid camera estimates are ordered by capture time before native
fusion. Cross-camera agreement is diagnostic; it does not certify a mount by itself.

The Numbers pose sink feeds the native drivetrain estimator and the PhysicsCore observation path.
Current autonomous `AutoContext` hooks use `physics.motion().pose()` and the existing motion
eligibility predicate. ARES/framework callers can use the new read-only `Numbers.cameraRig()`
snapshot: configured camera descriptors, current health, native and framework control poses, age
of accepted localization evidence, measured-motion eligibility and localization trust. The
snapshot cannot command a camera, drive, or shoot. `localizationTrusted` excludes the teleop
shot-only odometry carry. Autonomous callers must retain their route and motion safety gates.
This exposes perception to the staged ARES framework; it does not implement ARES navigation or
prove autonomous performance from camera count.

Equal-capture agreeing peers remain one temporal sample for shot qualification. A contradictory
equal-capture peer revokes the shot certificate and carry; fresh post-conflict temporal evidence
is needed. Camera/wheel checks, collision/tilt invalidation and carry budgets remain in force.

During held scoring/preparation, only the rear shooter narrows to our hub's tags after its own
fresh hub visibility debounce. LEFT and RIGHT retain all 32 field tags, so a sideways view can
continue localization while the rear aims at the hub. Existing mode flags and shot gates remain.

A confidence-handoff defect was found in the previous single-camera shot helper: at 3 m, the
existing uncertainty formula gives 0.05875 m for two tags and 0.1175 m when only one remains
(before ambiguity scaling). The latter crossed the unchanged 0.10 m shot-certificate threshold
and erased prior qualified evidence even though the remaining pose still fused. That could
switch the aiming measurement source. The candidate ignores a merely weaker finite frame for
shot certification while retaining the prior certificate's original time and travel budgets.
It never treats weaker frames as new qualifying samples. Contradictory, invalid, collision,
tilt and stale native evidence still revoke eligibility. The existing 1.5 s / 1.0 m shot-only
carry then expires unless genuinely qualified camera evidence returns. This fixes the identified
software handoff; noisy one-tag solves, bad transforms or real vibration still require logs and
hardware testing. Three cameras do not automatically eliminate physical aiming jitter.

The held hub request now independently retains the existing 0.75 m/s translation ceiling
(scaled by the existing driver mode) while teleop RT is held, including pre-spin, manual yaw,
fallback and transient pose loss that stops automatic aim. Previously an inactive aim could
remove that command ceiling. The limiter and every teleop send use the held ceiling; yaw stays
under the driver's existing priority. Normal release resumes through the existing limiter.
Y/shuttle, force and defend arbitration clear the normal hub request; autonomous commands retain
their existing behavior. The explicit AssistShadow debug mode keeps its established raw-stick
release semantics; only its still-held hub request gains the independent ceiling. This command
protection does not establish that loaded physical velocity tracks the requested ceiling.

## Setup without replacing a working profile

From this checkout:

```powershell
python tools/multicamera_setup.py plan
python tools/multicamera_setup.py inspect --camera left --pipeline 0
python tools/multicamera_setup.py pipeline --camera left --pipeline 0 --patch measured-pipeline-patch.json
```

`plan` and camera write commands without `--apply` make no hardware connections. `inspect` makes
only GET requests and saves status, active pipeline and hardware reports under
`recordings/camera-setup/`. Inspect each existing profile before editing. A partial patch uses the
actual returned settings names/types; it cannot set mount, calibration, map or IMU fields. An
authorized `--apply` requires connected, fresh, disabled Driver Station state outside FMS before
each POST, saves a before snapshot, sends only the patch, and compares pipeline readback.
No OS, hostname, IP, lens calibration or robot-orientation writes occur. Keep the rear's successful
pipeline and lens calibration. Do not copy exposure settings blindly to the new cameras.

Mounts are stored canonically as NWU in robot code, converted by the existing Catalyst API
discovery path. For a classic camera UI the table above is forward/right/up and positive-up pitch.
The manifest prints both conventions. Record actual OS/API before touching signs: generic public
documentation currently describes the classic API, while the source supports a newer API path.
Do not infer the installed convention from an OS label alone. In particular, never use REST
`update-robotorientation` for static setup: official documentation says it disables NT orientation
until camera restart, which would break continuous gyro yaw delivery to MegaTag2.

## Restore practice tag 1/4 overrides before a real field

There are no tag 1/4 geometry overrides in Numbers Java source. Any practice-map changes live on
the camera or in an edited map. Back up/export the active camera map in the camera UI before a map
change; the public HTTP API has no map-download/readback route used by this tool. Check which
official field layout the next venue actually uses. For a confirmed 2026 welded layout:

```powershell
python tools/multicamera_setup.py restore-fieldmap --camera left --pipeline 0
```

The offline preview checks the exact bundled `tools/field-assets/FRC2026_WELDED.fmap` SHA256
`5a2b0ce9069cf0e52602939121aa1f0bf3cdc5bc9adf8744eeebaf67350effbe`. It includes all 32 nominal
tags, including unmodified tags 1 and 4. After explicit authorization, repeat with `--apply` for
each required camera. This replaces that camera map resource, so use it only for the venue's
confirmed layout. HTTP acceptance is not proof of the camera's live map. Inspect/reselect the
intended map in the UI and test independently measured poses, including tags 1 and 4 if visible.
Camera fiducial filters are selection policy, not geometry restoration.

## Fault containment at the shop

Use a separately protected power branch for each camera, with the rear shooter's branch independent
of either side camera. Limelight's LL4 quick-start specifies 18–20 AWG wiring and a 5 A or 10 A
breaker. LL4 does not support PoE; the accelerator requires external 12 V power. Confirm the actual
accelerator model, connector and power wiring before modifying the robot.
Use individual home-run Ethernet links rather than routing another camera through a camera/cable
daisy chain. Battery, distribution panel, switch, radio and Systemcore may still be shared failure
points; actual switch ports and cable routing must be inventoried before claiming stronger isolation.
While disabled, disconnect each side camera's power and Ethernet separately and confirm the rear
remains healthy and the other valid sources keep fusing. A passing side-fault check cannot establish
that vision will never be lost. Wiring guidance: [official LL4 quick-start](https://docs.limelightvision.io/docs/docs-limelight/getting-started/limelight-4).

## Shop acceptance sequence

1. Keep the robot disabled. Inspect all three physical identities, address conflicts, LL4/accelerator
   hardware, OS/API, lens calibration, active AprilTag pipeline, tag family/size and selected map.
   Preserve physical wheel/intake/hood calibration and rear camera settings.
2. After authorized deployment with `tools/deploy.py`, verify build identity. Request the existing
   read-only `tools/preflight.py` when ready for a robot check; it now covers the three planned
   identities. Missing cameras remain diagnosed rather than silently disappearing.
3. Show each camera known tags in turn. Verify continuously fresh gyro orientation, multi-tag count,
   capture age, accepted/rejected reasons and per-camera transform. A visible primary tag alone is
   insufficient. At taped known robot-center poses compare all sources and both fused poses; slow
   spin should hold position within the accepted shop tolerance (initial goal 10 cm). Isolate any
   source with wrong geometry before driving.
4. Check side global-tag availability while held RT selects the rear hub policy. Cover/unplug one
   camera at a time: remaining valid cameras should continue fusion and the missing source should
   report stale/disconnected. Conflicting camera positions must not grant shot qualification.
5. Use `tools/record.py` on the shop laptop only when requested. It now includes all three raw
   cameras, camera health and DriverView evidence. Do not leave recording running on the field
   laptop during matches. Recheck loaded stationary/moving shots and a selected physical auto only
   after explicit motor-operation authorization.

Telemetry metadata is under `/Catalyst/Numbers/Cameras/<name>/`: `Role`, `Address`, `StreamUrl`,
`Connected`, `Health`, `FreshKnown`, `Fresh`, `FrameAgeSeconds`. URL configuration does not prove
video delivery. Metadata roles are `rear`, `left`, `right`; the setup CLI uses `shooter` as the
operator alias for the rear camera. Unknown frame age is NaN with `FreshKnown=false`; no target visibility is invented
for missing classic topics. Existing detailed per-camera health remains under
`/Catalyst/Vision/Health/<name>/`. Dashboard DriverView is one atomic 10 Hz JSON state under
`/Catalyst/Numbers/DriverView/State`; absent/stale pose, alliance or command evidence must remain
unknown. Console's approximate flat rectangular panorama uses angular cylindrical projection with
nominal camera FOV and small explicitly estimated seam blends, retaining the three raw views.
The uncovered front and missing-camera sectors stay blank. Alignment is pending shop verification;
it is not full 360-degree coverage, synchronized imagery or measured scene depth.
The automatic Console camera popup is limited to a trusted opponent-zone state; home, neutral,
unknown and stale states do not open it automatically. Manual viewing remains available. This
display policy does not change the robot's alliance-relative zone geometry or drive behavior.

Official protocol references: [REST API](https://docs.limelightvision.io/docs/docs-limelight/apis/rest-http-api),
[NetworkTables API](https://docs.limelightvision.io/docs/docs-limelight/apis/complete-networktables-api),
[software changelog](https://docs.limelightvision.io/docs/docs-limelight/software-change-log).
