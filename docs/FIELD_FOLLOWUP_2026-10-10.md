# October 10-11 field follow-up

## Current prepared update: repaired intake and auto/aim recovery

Both intake drives are repaired. The prepared source restores **CAN 50 as the
counterclockwise-positive leader and CAN 31 as its opposed follower on `can_s4`**. The shared
60 A stator ceiling, default 12.55-inch opening, optional reach, 7-inch ramp tuck and physical
travel/zero calibration stay unchanged. The previous emergency right-only arrangement below is
history, not the current prepared motor configuration.

Collection applies one final **4% output reduction** to the saved/live request and its boost:
7.2 V produces 6.912 V; boosted 8.1 V produces 7.776 V. The tuning value remains the request;
`Numbers/Intake/CommandedVolts` reports the actual output. Saved requests are not rewritten or
repeatedly migrated. Feed/agitation 3.25 V, retract assistance 2.75 V, eject -6 V and clearing
reverse -4 V remain separate and unchanged.

Automatic collection recovery now observes both motors. Either motor's fresh, status-valid
low-speed/high-current sample can establish a stall, even if the partner is stale. Speed and current
must belong to the same motor; missing feedback cannot manufacture a stall. The existing startup
grace, confirmation, stop/reverse/settle timing, three-attempt budget and disabled/reverse-expiry
neutral guards remain. Combined shooting/feed collection never starts automatic reverse.

Physics Core now receives pose, chassis velocity and module velocities from one coherent native
drivetrain frame, avoiding disagreement from asynchronous mixed samples. The heading disturbance
observer learns only when aim actually owned the previous yaw request; driver/path yaw does not
train it against an unsent aim command. Heading-reference integration uses substeps no longer than
20 ms on longer loops, retaining the existing gains and bounds. These are software corrections,
not proof of field accuracy or physical traction.

Two-pass autos keep shooting during their physically clear return. Their final volley receives the
actual remaining auto time **less 0.35 seconds reserved for command cleanup**, with the independent
19.8-second timeout retained. The first finish, second-pass admission and normal pose, heading,
hood, RPM, level and steadiness gates remain. The final window is an opportunity to feed when ready;
it does not force an invalid shot or guarantee an empty hopper.

Status: the earlier dirty `0deb021` deployment successfully restarted with the repaired pair and
physics/aim changes. The subsequent vision-reader fix and final-volley cleanup reserve are newer
source; their final validation and deployment are recorded separately. Consult `Build Verification.json` for the actual
packaged/deployed revision rather than treating the chronology below as a readiness declaration.

Quick controls and checks after the new build is verified deployed:

- Hold **LT** to collect; releasing it stops the rollers and leaves the intake out. Confirm both
  rollers pull inward together and transfer one Fuel without pulley slip before a larger pile.
- With LT held, right-stick click selects **+0.10 inch** (12.65); left-stick click selects
  **+0.20 inch** (12.75). Both means +0.20, not an accumulated +0.30. Release the clicks and the
  selected reach stays; **D-pad up** retracts and resets it. Auto uses ordinary 12.55-inch reach.
- **B** taps the existing manual unjam. Automatic recovery is collection-only; watch
  `Numbers/Intake/JamRecoveryPhase`, `JamRecoveryAttempts` and `CommandedVolts` for a natural stall.
- Hold **RT** for normal shooting. Manual right-stick turn pauses feeding while keeping RT held;
  release the stick to reacquire normal aiming/localization readiness. **Y** holds shuttle mode.
- Choose the exact deep one/two-pass or trench disruptor name in Driver Station. To choose in
  Console, Driver Station must select **Selected on dashboard**. Verify the alliance and placed
  start against the route preview; a preview is not a measured robot trajectory.

## Current held-shoot steering and trench disruptors

Hold RT for normal hub shooting. Move the right stick to steer: the driver owns yaw, auto aim
yields, the shooter keeps spinning, and feeding pauses. Release the right stick while keeping RT
held: auto aim resumes, and feeding waits for a new usable, agreeing tag localization frame
captured after manual steering. Then the existing bounded odometry carry applies if tags are
briefly lost. Turning is not a cancellation of the held shot request. Releasing RT stops shooting.
Force-shoot and automatic/shuttle shot gates retain their existing behavior and saved tuning.

Current new choices in BOTH Driver Station and Console:

- Left deep 1-pass
- Right deep 1-pass
- Left trench disruptor
- Right trench disruptor

One-pass routes use the current deep first collection, default reach, repaired paired rollers and stall
recovery, then tuck for the square bump return and shoot while moving after ramp clearance. Their
normal aimed stationary finish is 2-3.25 seconds; they never start a second collection pass.
Two-pass routes and Center back-and-shoot remain. Shallow, Leave, Shoot and leave and the old
Middle disruptor menu entries are removed.

Both disruptors start at their matching one-pass trench mark. They exit through the trench tucked,
curve into the neutral Fuel strip, and bumper-sweep at Blue-authored x7.60 m, 20 cm farther toward
midfield than before. Right mirrors the side; Red rotates the whole route. They never request
collection/eject/shooting, cannot leave until tucked, and stop drive output if tuck is lost.
Existing caps, 12-second route bound, 19.8-second global timeout and idle/neutral cleanup remain.
See AUTO_ROUTES.md and Auto Routes.html for start marks and every actual authored route.

The old Numbers 2359b92 side sweep was reviewed as a historical curve reference. The current
disruptor uses its own footprint-checked trench geometry. Preview lines show waypoints, not
physical footage. Simulation cannot establish real ball displacement, bump traction or accuracy.

Hub-tag acquisition rejects rawfiducials records older than 0.25 seconds. A camera dropout restores
all-tag acquisition after the existing debounce. MegaTag2, existing pose carry and successful shot
calibration remain. Rear camera address is 10.58.5.13; exposure/mount settings are unchanged.

The sections below are an implementation chronology. Their original "now" statements, right-only
hardware, older reach values and offline/deployment status describe that stage, not this prepared
update. The current guidance above supersedes them. Build Verification.json distinguishes the
prepared build from the last verified deployed robot commit.

## Earlier deeper sweep collection and automatic stall recovery

The shallow sweep now reaches x 7.58 m instead of 7.52 m and collects square across the field
at -90 degrees in the Blue left route, mirrored for the other side/alliance. The intake mouth
starts about 22 cm deeper in the ball strip and keeps that depth through the first 1.8 m strip.
The shorter second strip retains its original x 7.52 m / -105 degree / 1.2 m geometry to keep
its clearance and time reserve. The deep first sweep reaches x 8.65 m instead of 8.50 m, adding
15 cm of depth. Existing shallow/deep center-line policies, drive speeds, bump gates, retraction,
second-pass time admission and 19.8-second cleanup remain. Center back-and-shoot keeps its route.

The first aimed finish stays at 0.6 seconds. The second finish keeps its 0.6-second minimum
and allows up to 0.9 seconds, giving normal readiness and feeding another 0.3 seconds of margin.
The return still shoots on the move, and every shot gate remains. The second-pass reserve stays
9.1 seconds and the global deadline stays 19.8 seconds. Shot RPM/hood tuning is preserved.

Autonomous OUT collection uses the same bounded stall recovery as held teleop intake. A fresh
loaded motor stall stops the usable right roller, reverses at -4 V for 0.20 seconds, settles,
then retries. The integration regression exercises repeated auto coordination and a full hopper;
three failed attempts exhaust the budget and hold the motor neutral until collection ends.
The damaged left CAN 50 stays neutral. Homing, combined shooting/feed collection and active
shot compaction do not start automatic reverse. A slipping pulley with a spinning motor cannot
be identified as a motor stall; software cannot guarantee clearance of a mechanical jam.

After deployment, check the selected sweep's collection depth in a clear practice area, watch
Numbers/Intake/JamRecoveryPhase and JamRecoveryAttempts if a natural jam occurs, and confirm
retraction before the ramp. Geometry and native-output tests do not prove real bump traction,
ball counts or physical jam clearance.

## Temporary intake reach, stationary aim and drive reversal update

LT still runs collection only while held. With LT held, click the right stick for +0.10 inch
(12.65-inch target), or click the left stick for +0.20 inch (12.75-inch target). Either press order
works. Release the stick clicks and keep LT held: the selected reach stays. Releasing LT stops the
rollers and keeps the carriage at that reach. Repeated clicks never add more travel; releasing one
click after selecting the longer reach never shortens it. D-pad up/retract, defend, safe stow, homing,
autonomous collection or a program restart restores the ordinary 12.55-inch target. These levels
are temporary and are not saved in tuning/calibration files. Existing stall cutouts still clamp
the actual goal; the optional 12.75-inch maximum has a 12.80-inch native soft limit, about 0.40
nominal inch short of the recorded outer-stop geometry.

The camera source explicitly requests MegaTag2, as it already did by default. Its fused XY aims at
the fixed hub center; the selected primary tag and its tx do not supply the shot heading. Hub mode
continues to allow all eight alliance hub IDs. Regression publishes different MT1 and two-tag MT2
poses, then switches the primary tag; the MT2 pose and two-tag count stay unchanged. New diagnostics
show allowed IDs and fresh raw visible hub IDs; raw detections are distinct from the camera solver's
fielded/fused tag count. Camera networking and actual multi-tag frames still need live observation.

After aim has settled, only when translation is at most 0.10 m/s and yaw/reference rates at most
0.15 rad/s, a small outside-band correction must stay on the same side for 40 ms before restarting
the turn. Alternating frame bearings no longer immediately restart it. Initial acquisition,
moving shots and corrections over 5 degrees remain immediate. Raw current shot-readiness and all
localization/hood/RPM checks remain; this does not declare a noisy shot ready.

Normal un-aimed teleop can now re-anchor a retained velocity that ran ahead of the actual wheels
once on a new opposed stick reversal. It requires a fresh, agreeing native measurement and trusted
motion, then applies the same physical vector acceleration/braking limits. Aimed drive and auto
retain their existing limits. New telemetry under Numbers/Shared records ReversalReanchored,
RetainedSpeedBeforeAnchorMps, MeasuredSpeedMps and NativeVelocityAgeSeconds. Software tests do not
prove a shorter physical stopping distance or a particular reversal time.

Quick hardware check after disabled deployment: check each reach combo, release the clicks while
continuing LT, then D-pad up and redeploy normally. Test a small strafe reversal in a clear area.
For stationary RT, compare camera fused tag count, visible raw IDs, target heading and actual gyro
heading to separate pose noise from a heading-control oscillation. Preserve the successful shot tune.

## Simple center preload auto

Select **Center back-and-shoot** in Driver Station, or select **Selected on dashboard** in Driver
Station and choose **Center back-and-shoot** in Console. Place the robot on the center starting
mark, square to the field, with its rear shooter facing the hub. The authored robot-center pose is
Blue (3.55 m, 4.0345 m, 180 degrees), or Red (12.991 m, 4.0345 m, 0 degrees).

The routine clears drive output, requests intake stow and waits for actual stow, bounded at three
seconds. It warms the shooter during a straight retreat toward our alliance wall, up to **77 inches
of travel**, capped at 1.2 m/s and bounded at four seconds. A new healthy, trustworthy accepted
vision pose can end retreat early after at least 0.4 m and one-third of a second. The 77 inches is
travel, not the final hub range; a full retreat ends roughly 3.03 m from hub center.

It then stops translation and uses normal aimed shooting for the rest of the 19.8-second routine.
Existing pose, heading, hood, RPM and steadiness checks still control feeding. It does not collect
balls or cross a bump. Failed stow aborts without driving or firing; timeout/interruption stops
drive and intake and releases aim. A drive timeout can proceed to normal guarded shooting at the
actual estimated position. Desktop command and geometry checks do not establish physical shot
accuracy or full travel on the robot.

## Additional extension and reduced collection load

The shared fully deployed target increases another 0.20 inch, from 12.35 to 12.55 inches, in both
teleop and autonomous OUT. The native forward soft limit retains 0.05-inch slack at 12.60 inches.
The original 11.8-inch calibration reference, measured travel/zero/scaling and 7-inch tuck remain.
The sweep footprint checks include the extra 0.20 inch of reach.

Collection voltage decreases 10%: the default 8 V becomes 7.2 V and the two-second boosted 9 V
becomes 8.1 V; the actual collection maximum is 9 V. The existing tuning knob reports actual volts.
Tuning revision 3 scales saved revision-1/2 collection voltages once, so an old saved setting cannot
undo this reduction after startup. Its disabled atomic save and every shot setting are preserved.
Low-voltage shooting/retract assistance, ejection and the gentle -4 V recovery pulse stay unchanged.

The roller stator limit decreases from 75 A to 60 A to reduce stall torque. Jam detection remains
45 A with the bounded three-attempt recovery; damaged left CAN50 remains neutral. These changes
reduce commanded load but do not establish the strength of a damaged pulley or eliminate mechanical
binding. Check the repaired mechanism with a loaded intake before relying on it in a match.


## Teleop drive responsiveness

Normal and aimed teleop now use native closed-loop wheel velocity by default, with the existing
voltage-output drive gains. A live Driver feel switch restores the previous open-loop requests.
Normal un-aimed teleop uses a 0.95 physical launch margin rather than 0.85, retaining preset limits,
vector braking, current limits and top speed. Aiming keeps its established physical margin and
0.75 m/s scoring cap. Autonomous request mode and path settings are unchanged. See
[Drive response check](DRIVE_RESPONSE_CHECK.md) for the short hardware check and fallback.
This offline change has not been physically validated or deployed while the robot is unavailable.

## Automatic collection-stall recovery

Collection on the usable right CAN31 now watches cached, status-valid motor velocity and stator
current, each no older than100ms. After250ms of startup grace, speed at or below5 motorRPS and
at least45A continuously for200ms initiates a bounded clearing cycle: neutral120ms, reverse at
-4V for200ms, neutral80ms, then forward collection at its existing baseline with a fresh startup
window. Three recovery attempts are permitted per continuous collection request. A further
confirmed stall holds only the intake roller neutral until release/idle/eject or another request
mode change or disable; feedback/request-timing interruptions do not erase the three-attempt
budget. This never blocks startup, autonomous loading or Driver Station enable.

Collection boost restarts after recovery. Auto collection and ordinary held intake use recovery;
combined scoring/shuttling collection, ordinary shot agitation, retract assistance and carriage
homing do not initiate an automatic reverse. Disabled loops neutral both intake motors and reset
recovery even if the managers are paused. Invalid or stale feedback cannot initiate a recovery;
loss during clearing cancels it to neutral and retains the retry budget; a request gap or clock
discontinuity also preserves the budget and inserts neutral settling. A separate periodic deadline
stops an expired reverse pulse even while the managers are paused. Damaged CAN50 stays neutral, and current limits,
carriage travel/zeros, shot tuning and autonomous routes are unchanged.

This detects a loaded motor stall, not a pulley slipping while the motor still turns. Thresholds
and clearing effectiveness require a loaded hardware check. The robot was unavailable during
this implementation; report build/test/push separately from deployment.

## Bump transit and two-pass timing correction

The sweep autos retain their authored 3.0 m/s braking plan and clear 2.10 m shot endpoint.
A known square, tucked bump crossing with fresh inclination requests up to 3.5 m/s (about
10.45 V before native limits), rising at the existing 3.5 m/s-squared acceleration limit.
Turn allocation is bounded by actual module-speed headroom so turning does not normalize away
that translation demand. Supply/stator limits and the native 40 A lower supply limit remain.

The physical-incline latch prevents wheel-derived arrival or shooting handover while the chassis
is tilted. A level crest retains forward travel until directional whole-body exit and path
progress agree, followed by 100 ms of fresh level attitude. The bounded recovery stays in its
known lane, tucked and within 10 degrees of the square crossing heading. Missing IMU, lane loss,
untucked carriage, or excessive heading error stops recovery. Clearance continuation is limited
to one second, and the physical-crossing latch to two seconds; path timeout remains seven seconds.
False wheel progress cannot release the second pass intake while it is still on the incline.
These checks use odometry and attitude; they cannot prove physical clearance during wheel slip.

The one-second stationary volleys are superseded by real shoot-on-the-fly return travel.
Once the carriage/body is clear at Blue x3.35 and the fresh level/normal scoring guards pass,
PREPARE_SCORE and MovingAim own the remaining 1.25 m return to Blue x2.10. Translation is
explicitly capped at 0.75 m/s even if aiming becomes unavailable; shot lead uses measured chassis
velocity. Authored bump waypoint speeds stay at 3.0 m/s so a scoring cap cannot slow its preceding
ramp segment. No one-second firing cutoff remains: normal shooting runs during the clear return
until the path finishes, then continues through a bounded 0.6-second endpoint finish. Routine
cancellation stops the shooter and intake as before.

The second-cycle reserve remains 9.1 seconds, admitting it before 10.7 seconds; the independent
19.8-second deadline and lost-path abort remain. Timing checks model the actual 0.75 m/s moving
shot cap and the recorded 2.76-second first tuck-gate wait on both sides/alliances and shallow/deep
variants. Additional physical delays can still shorten or cancel a second pass; these checks do
not establish ramp traction, shot accuracy or underside clearance.

Both auto OUT requests use the shared 12.35-inch deployed target, exactly 0.50 inch beyond
11.85. Ramp tuck stays at 7 inches. The right-only CAN31 configuration, damaged CAN50 neutral,
travel calibration, shot table and saved tuning are preserved.

## Larger intake opening after the right-only test

Thomas reported two-Fuel jams with the usable right motor and requested more full extension.
The operational fully-out goal is now 12.35 nominal inches, 0.50 farther than 11.85. Its existing
0.05-inch forward soft-limit slack gives 12.40. Original MAX11.8, REST4.85, FAR11.95,
EXTEND_SHARE0.85 and STOP13.202941 remain unchanged, so the recorded motor travel and encoder
mapping are preserved. Calculated clearance from the forward soft limit to the measured outer
stop is 0.802941 nominal inch; actual clearance depends on the existing zero being correct.
Stow/agitation ends at 7 inches. Right-only CAN31, CAN50 neutral, current limits, extension voltage,
stall cutouts and all homing/travel guards remain. Observe clearance and collection with one Fuel
before two. More opening may ease the transfer pinch, but cannot restore the missing left drive.
The read-only snapshot caught the disabled idle state, so it does not diagnose loaded stall current.

## Q24 pulley damage and emergency right-only intake

Thomas confirmed that the left intake drive pulley is slipping and requested right-only operation.
`Intake.RIGHT_ONLY=true` makes CAN 31 on `can_s4` the standalone powered roller, with clockwise-positive
output matching its previous opposed-follower direction. CAN 50 on the same bus receives only
`NeutralOut` at startup and every robot loop, including disabled/paused-manager loops. Find motor
refuses to energize the damaged left motor. Power allocation and mechanism health now use CAN 31;
there is no powered follower. The established 75 A stator limit and collection voltage/boost remain.
After pulley repair, restoring paired operation requires setting `RIGHT_ONLY=false`, rebuilding and
verified disabled deployment. Do not change CAN IDs or treat the inactive left motor as repaired.

Both Q24 logs are saved locally under this chat's `outputs/latest-match-2026-10-10/` directory.
They report build `3751937`. During collection, recorded left-motor speed stayed approximately
65–79 RPS; no recorded sample with at least 7 V applied had speed below 20 RPS. Collection stator
current peaked at 59.18 A, below the configured 75 A limit. These samples agree with a slipping
pulley/lightly loaded motor, but do not establish the cause of its mechanical damage: follower
speed/current and short mechanical torque transients were not recorded. More voltage cannot restore
lost mechanical torque transfer. One usable motor provides less available intake torque.

The Q24 auto waited 2.76 seconds at its pre-bump tuck gate, then showed approximately 9 degrees
of chassis inclination with severe Physics Core slip and little gyro-heading change, while wheel
odometry continued advancing. Requested yaw reached 4.5 rad/s during 3 m/s translation. The new
path control limits yaw to 1.5 rad/s on authored square bump crossings only while translating at
least 0.8 m/s with fresh finite inclination of at least 3 degrees. Stationary/gate alignment and
flat-ground behavior retain the existing turn limit. Path geometry, heading targets, current limits,
tuck/level guards and timing remain. This leaves wheel-speed headroom for translation; it does not
prove that underside clearance or physical traction is sufficient. Individual drive current and
voltage were not recorded, so motor current saturation remains unproven.

Before match use, the operator should briefly hold LT with one Fuel from clear of the mechanism:
confirm CAN 31 turns inward, CAN 50 stays unpowered, and Fuel crosses the intake into the hopper.
If Fuel remains pinched, repair the pulley/compression/drive linkage before trying more power.
Software checks cannot establish that a damaged single-motor intake will collect a large pile.

Source/native-request validation passed 52 focused checks across intake output/isolation, boost,
hopper sequencing, CAN metadata/Find motor and pure autonomous path/controller tests. The native
full-robot autonomous check failed in both combined and isolated runs: the first missed its endpoint
while the controller had long real-clock gaps; the isolated run reached the first shot at 7.72 s,
returned without Lost, and deliberately skipped pass two after its admission deadline. It failed
on only 1.305 s of actual SCORE state against a greater-than-1.5 s assertion, with heading readiness
cycling during the 2.2 s volley. These failures remain unresolved. The desktop model has no physical
bump, so it cannot validate ramp traction/clearance or the new inclination-dependent turn allocation.
Independent source review found no actionable blockers. A compiled distribution is preparation;
only an exact robot-reported commit confirms deployment. No physical right-only test is claimed.

## Q7 follow-up and current controls

The closed `WPILIB_20261010_174917_CAEL_Q7.wpilog` is saved on this laptop under this Codex chat's
`outputs/latest-match-2026-10-10/` directory. Q7 ran `f5049c9`, selecting **Right deep 2-sweep**.
The return stopped collection at 608.91 seconds; no SCORE state occurred in auto. The chassis-level
check stayed false from approximately 611.35 through 647.75 seconds, consistent with being stuck
on the bump. Auto travel selected its 70 A upper supply limit. Native configuration still retains the 40 A lower limit after one second of limiting; this is not a sustained 70 A allowance.
Every attempted tracked shuttle waited mainly on POSE LOST: some estimates were outside the field;
others had slip/impact invalidation without an agreeing repair. Hood readiness was not the blocker.

Autonomous OUT now arms collection immediately, including a loaded hopper. Full-hopper floor and
feeder protection still apply. STOW, auto finish, cancellation and idle disarm that collection request.
Shot preparation takes precedence; a loaded-shot recovery cannot restart the intake's agitation.
The return keeps the full chassis square until it clears the bump and delays braking until clear.
Bump travel now requests 3.0 m/s, collection up to 3.2 m/s, trench travel 3.4 m/s, with bounded turn-in segments to avoid
losing time rejoining after a fast corner. Standard sweeps finish with a bounded stationary volley at the clear return pose
(Blue left: 2.10 m, 5.464 m), each volley lasting 2.2 seconds. Hood/RPM preparation begins at the earlier clear
point; an explicit scoring request follows arrival. Custom moving-shot paths
retain the 0.75 m/s scoring cap. Existing current, slip and level limits remain.
This does not prove the chassis can physically clear the bump; check for underside contact if it
still beaches. Wheel odometry can advance while a stuck robot's wheels spin.

- **RT held:** existing normal tracked scoring/zone behavior, using the successful saved tune.
- **Y held:** existing tracked shuttle; it waits for usable position and alignment.
- **Y + D-pad right held:** explicit manual shuttle. Stop, aim the rear shooter toward a clear
  receiving area in our zone, then hold both. It uses the existing 8.71 m feed point (2300 RPM before
  saved feed trim) and calibrated maximum hood; it does not autoaim or infer an unknown distance.
  Feeding requires speed at most 0.2 m/s, turn rate at most 0.35 rad/s, level/fresh attitude,
  ready homed hood and ready flywheel.
  Release either button to end manual feeding. Releasing D-pad right with Y still held resumes
  tracked shuttle. Releasing Y with D-pad right still held stops; release and freshly press D-pad
  right before a close force shot can start.
- **D-pad right alone, fresh press and held:** existing fixed 1.42 m close, manually aimed force shot.
- **LT held:** intake; **D-pad up:** retract; **D-pad left held:** eject; **B tap:** timed unjam;
  **X held:** X-brake; **A press:** defend toggle; **RB held:** drive/intake current priority.

Normal shooting calibration, roller motor IDs and buses, measured intake stops, flywheel gains,
and persistent setup/tuning files are preserved. The existing velocity limiter already applies
braking to a reversal; Q7's effective launch limit was about 9.17 m/s squared. No unmeasured global
current or reversal-limit increase was applied.

## Subsequent intake and two-pass corrections

Both sweep returns now request tuck immediately after collection and verify actual retraction at
a tight gate before crossing the ramp. Shot preparation releases tuck after clearance. Returns
cross square at 180 degrees rather than spending the approach making the larger 90-degree turn.
The path's former 0.75 m/s final-point cap also slowed its preceding ramp segment; removing that
cap lets the follower retain traversal speed until braking entirely beyond the ramp. The separate
moving-shot scoring cap remains 0.75 m/s.

The second pass uses the shorter direct bump route. Its former trench detour and fixed nine-second
start cutoff could prevent a selected two-pass routine from ever starting pass two. Admission now
reserves 10.3 seconds before the 19.8-second deadline (start by 9.5 seconds); significant delays
can still skip it. The second strip is shorter, while the deep first strip remains 2 m. OUT fires after
the whole body clears the crossing, before the collection segment. The route provides extension
lead time; physical extension completion before Fuel contact still needs a robot check.
The second collection's alignment gate is below its strip, keeping the whole remainder ahead of
the gate's entry plane. Previously crossing behind that plane repeatedly rearmed alignment and
prevented the second pass from completing. Endpoint arrival is now latched during command cleanup;
an extra odometry sample cannot cancel a successfully completed leg and incorrectly mark it lost.
Collection holds 2.6 m/s through its first 0.5 m to complete the turn, then requests 3.2 m/s.
The shallow approach is capped at 2.2 m/s; the deep approach at 2.6 m/s. The rejected 3.8 m/s
deep approach took longer to complete in simulation because of overshoot and path recovery.
The carriage's outward voltage ceiling rises from 3 to 4 V; retraction remains limited to 3 V,
with the existing current, stall and calibrated travel protections. Check for binding or harder
end-stop contact in a disabled-to-test sequence before using the faster carriage in a match.
The fully deployed operational target is 11.85 inches, 0.05 inch farther out. The original 11.8-inch
calibration reference and measured-travel scaling remain unchanged; tuck and agitation still end at
7 inches. The motor soft limit becomes 11.90 inches, retaining its existing 0.05-inch slack.

Collection now adds 1 V after **more than two continuous enabled seconds**: the default 8 V
becomes 9 V, capped at 10 V. This measures continuous collection commands, not detected balls or a jam.
Stopping, ejection, shooting agitation, retract assistance, disable, or an interrupted command stream
resets the timer. Hopper updates collection each loop, including a full hopper, while retaining its
floor/feeder protections. `Numbers/Intake/CollectionBoostActive` and `CommandedVolts` show the request.
The configured roller open-loop ramp is already zero; there is no ramp delay to remove.

Normal scoring gains an independent `Numbers/Shooter/ScoreRpmTrim`, default **1555/1560**
(0.996795): approximately 5 RPM lower at 1560 RPM, with proportional changes at other distances.
This applies to normal scoring, auto and SOTF, preserving the successful table and other saved trims.
Shuttling and exact temporary manual RPM remain unchanged. The manually aimed close-shot preset
receives the same small RPM correction; its fixed distance and hood setting remain unchanged.
The new trim is included in disabled-only persistence; old saved files obtain its code default,
and explicitly saved values take precedence. The offline tuner divides it out before saving a
successful measured point. `score 1` removes this small correction. Restoring the original baseline
also resets it to 1, including when using the older five-setting baseline file.

Source changes require a verified disabled deployment. Physically check the intake boost with a
loaded pile and check normal shot height before relying on either adjustment.

The subsequent single inward agitation stroke defaults to 1.2 seconds instead of 1.8: 50% faster
commanded travel before the tiny full-extension adjustment. A full 11.85-to-7-inch stroke requests
about 4.04 inches/second. It still begins near 90% flywheel speed, holds its endpoint, and freezes while a
loaded shooter recovers. Those RPM-recovery pauses can also cause waves; faster agitation does not
bypass them. Sweep duration, goal and target speed are logged under `HopperManager/Sweep*`.
The old revision-1 saved 1.8-second default migrates once to 1.2. Custom durations remain intact;
revision 2 saves only disabled and permits a later deliberate 1.8-second setting to survive reboot.

Capped scoring now caps both the requested and retained driver velocity before acceleration
limiting. The limiter also follows the aim's actual last command. Previously full-speed stick input
could accumulate behind a slow scoring cap, delaying a left/right reversal while the robot was
actually moving slowly. Uncapped driving retains its existing physical acceleration/braking limits.

## Earlier practice-slot changes

The robot was disconnected after the earlier practice slot. Source changes and desktop tests do not change
the robot until a disabled deployment is verified. Preserve `numbers-tuning.properties` and
`numbers-setup.properties`; existing saved shot settings take precedence at startup. The recorded
77-inch made volley has manual RPM 0, RPM multipliers 1 and hood offset 0. No new physical table values
have been inferred from that record or substituted into the existing successful table.

Shooter recovery adds only positive RPM-shortfall assistance: 3 A per RPS, capped at 10 A, during preparation
and loaded shooting. Assistance is zero at/above target. Existing native gains and current limits
remain, and scoring transport pauses during sustained 100 RPM underspeed. The desktop voltage plant
omits additive current feedforward; tests establish bounds and sequencing, not loaded shot accuracy.

Shuttle preparation and active feeding request 45 degrees, limited by the existing measured hood
travel. Warmup keeps the hood down. Scoring hood settings are preserved. Shuttle time-of-flight data
was measured with the older 35/40-degree settings, so moving shuttle lead at 45 degrees is provisional;
validate a stationary shuttle before relying on moving lead.

Normal shooting can bridge tag loss for up to 6 seconds from a real agreeing camera capture, or
5 meters cumulative travel, whichever comes first. Drivetrain odometry remains the pose source;
fresh Physics Core and accelerometer data must pass health, uncertainty and disturbance checks.
An impact or slip revokes carry until a newer agreeing vision fix. These bounds are guards, not a
promise of shot accuracy. Unknown or stale acceleration is no longer treated as zero acceleration.
Normal commanded acceleration still pauses unsteady shots but does not permanently discard pose.

Shuttle target selection holds its side through midfield noise with a 0.25-meter hysteresis band.
Default alignment turn-rate limit increases from 3 to 3.5 rad/s; proportional gain remains 6.
Reference bandwidth and acceleration remain at the established 7 rad/s and 12 rad/s squared:
the trial 8/16 settings failed the full robot's settling test and were removed. Existing deadbands
and driver override are preserved.
Aim gain, turn rate and shooter-exit offset now save with existing tuning on disable.

The offline tuner saves up to four successful measured distance/RPM points, including 77 inches,
after a recorded volley marked made. Persisted base points interpolate through the measured span;
original knots remain outside. Global and near/far multipliers apply exactly once. Saving turns off
temporary manual RPM, checks disabled atomic-save completion, and journals the point locally. It
does not rewrite the native gains, hood offset or existing multipliers. Option 5 explicitly restores
the original baseline and clears measured points; use it only when you want that reset.
Only normal scoring volleys qualify; fixed-distance force shots cannot become normal table points.
Changes to shot trims or hood offset after a successful volley require another test before saving.

Camera exposure is a separate on-device pipeline setting. Official Limelight documentation describes
fixed exposure and recommends the shortest exposure that still tracks tags, with gain balancing and
additional exposure in dim venues. The Limelight 4 camera configured here cannot be inspected while
offline. A supported native auto-exposure control has not been verified; do not enable an invented
pipeline field or a controller that changes brightness solely because tags leave view.

When connected, inspect the current camera input settings and save a stable event-lighting pipeline.
Use the shortest reliable exposure, correct 165.1 mm tags and full 3D field map. If bright/dim lighting
requires different settings, use saved pipelines with the same calibration/map. Changes through
the REST API require `flush=1` to save; the web interface saves pipeline changes automatically.

Earlier validation: the full regression run completed 385 tests with one alignment-settling failure.
Restoring the established reference settings resolved that failure without weakening its assertion.
Final affected-class reruns validate the review fixes; Python tools completed 51 checks, 3 skipped.
Simulation does not replace physical acceptance of loaded flywheel recovery and shuttle range.

Sources:
- https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltags
- https://docs.limelightvision.io/docs/docs-limelight/apis/rest-http-api
- https://docs.limelightvision.io/docs/docs-limelight/getting-started/limelight-4


## 2026-10-19 held shift shooting, driver modes and aim tracking

RT pre-spins immediately, feeds using table flight time plus existing feeder transit, and switches
between hub scoring and cornerward shuttling only with a trusted zone. Unknown FMS winner remains
permissive; a valid FMS time can recover a mid-match restart without quantizing every robot loop or
repeatedly rewinding on a retained reading. Held-release and shift-end feed cutoff are tested.

RB is now held boosted collection and 70% drive/strafe/rotation, including FACE/BUMP/HOLD/AIM rate
limits. Jam reversal, voltage/stator bounds and active shot power allocation remain authoritative.
A defense explicitly zeros shooter/FF and suppresses idle/warmup, retracts intake and uses existing
brownout-protected drive priority. Cameras stay on. All profiles now shape translation radially.

ScoreRpmOffset=-5 RPM is additive and separate from successful calibration; live manual targets and
shuttle stay unchanged. Offset saves on disable; measured-point inverse and baseline restore are
updated. See DRIVE_TEAM.md for current controls and the exact rollback setting.

HeadingTracker fixes measured stationary-rate chatter and variable-loop command-delay modeling;
source-basis changes clear derivative/observer history while retaining the bounded heading reference.
Numbers projects only a trusted fresh coherent measurement to control time and requires a fresh gyro.
No blind trust window, measured table, CAN mapping, IMU mounting or motor gain is broadened.
This batch is prepared offline; deployment and physical jitter/shot validation remain outstanding.

The production pad check found an additional upstream source of snapping: WPILib 2027 Gamepad
defaults each stick axis to a 0.1 deadband. Numbers now sets those wrapper stick deadbands to zero
so its own circular translation and independent turn deadbands apply once. Trigger handling stays
unchanged. A simulated real-pad regression retains the 0.01 sideways component of a 0.8 forward
input and checks both translation components and turn scale exactly once with RB and restore on release.


Validation: 244 robot regressions across 45 classes passed with zero skipped/errors/failures,
including the production gamepad path, whole-robot shooting simulation, native aim output,
shift/zone/defend transitions, loaded-speed recovery, intake jam protection and saved tuning.
The 10 offline shot-tuner tests and devtools version check passed; offline assemble produced
the deployment distribution. Independent reviews covered both implementation areas and their
integration. A final controls-manifest check and saved-commit rebuild follow the source validation.
Deployment has not been attempted because the robot is unavailable. Physical shot/jitter, active
shift arrival accuracy and boosted-intake behavior remain shop checks, not simulation claims.


## 2026-10-19 RT/Y rollback and fail-open shift authority

Thomas confirmed RT hub-only and Y shuttle-only, while keeping calculated shift waits only when
FMS data is reliable. Previous wall-side primary/obstruction-backup shuttle targets are restored;
the added corner-first preference is removed. Existing side hysteresis and tables remain.

Held Y uses live range/aim when available, then the existing 8.71 m stationary manual preset when
pose/range is unavailable; it returns through tracked PREPARE on recovery. Only explicit enabled
teleop Y or the original manual chord can authorize preset transport. RT and autonomous never
select it. Normal feed now requires a valid live range even when optional cancellation is off.
Fresh native translation and fresh gyro rate are mandatory for fallback stationarity; stale zero
frames cannot authorize feeding. Wheel, hood, chassis and release guards remain.

HubActivity reads MatchState.getGameData(), the official single-character R/B alliance whose hub
is inactive first, normally supplied about 3 seconds after AUTO. Authority requires explicit
alliance plus DS/FMS, a current noncontradictory result, and fresh advancing FMS countdown whose
per-step AND cumulative progression matches local elapsed time within integer-clock uncertainty.
Missing/invalid/stale/racing/conflicting data fail open. Recovery qualifies a good clock sequence;
no timing uncertainty can become a permanent shot lockout. The known inactive shift still waits,
as requested. The existing close force shot bypasses hub timing; preflight/enable are unaffected.

Primary reference: https://docs.wpilib.org/en/latest/docs/yearly-overview/2026-game-data.html .
A valid-looking retained R/B identical to a new result cannot be distinguished by the one-character
protocol alone; current-period and live clock checks reduce that risk without claiming impossible
certainty. Physical accuracy and match outcome still require the robot; these are software contracts.

Validation for this follow-up: 96 targeted robot regressions across 15 classes passed with
zero failures, errors or skipped tests. Coverage includes the actual alpha7 HAL/DriverStationSim
game-data path on both alliances, scheduled arrival, FMS disconnect/recovery, contradictory and
malformed data, sustained raced clocks, live-to-preset shuttle recovery, stale-zero motion rejection,
invalid autonomous feed range, real-pad RT/Y priority, held-only shooting and the whole-robot
shooting simulation. Offline assemble and the devtools version check passed. Independent review
confirmed the final clock recovery and guarded shuttle behavior. A deployment artifact must also
identify the saved commit before loading; no physical deployment was attempted in this follow-up.

## 2026-10-19 SOTF creep response and measured stillness

Reproduced a controller defect before changing production: a perfect 0.02 m/s transverse creep
froze the reference on 219 of 250 measured steady-state updates and let heading error reach
1.190411 degrees. The instantaneous <=0.10 m/s test classified actual creep as stationary, so
quieting zeroed the reference's rate until the bearing left its noise band, then chased in bursts.

MeasuredStillness now evaluates signed field velocity and gyro over a short elapsed-time window,
with persistent quiet evidence before suppressing reference motion. Real nonzero creep uses
the existing moving bearing band; an exact-zero first frame still retains the old stationary
bearing-noise confirmation. Only confirmed rest may zero reference dynamics. Raw ballistic
velocity, gyro lever-arm lead, range, convergence and shot readiness are unchanged and live.
This is not an extra Kalman pose estimator or a long filter on the shot's physical inputs.

Production preserves the coherent native/Physics Core measurement timestamp through NumbersAiming,
ShotAim and HeadingTracker. Repeated controller ticks cannot create new sensor evidence. Gaps,
backward time, invalid frames and source changes clear stillness history. Persistent confirmation
also prevents a slow direction reversal's momentary zero signed mean from being called stationary.

The translation governor now uses the same live yaw-rate ceiling sent to Phoenix, including RB's
lower ceiling. Previously its constructor default could disagree with the live controller limit.
This is a separate feasibility correction, not proof of the primary scoring-speed stutter cause.
New active-only diagnostics: Numbers/Aim/ZeroMotionConfirmed, ReferenceRateRadps and BallisticRateRadps.

In the ideal reference-following unit model, fixed creep has zero frozen updates and maximum
steady-state heading error 0.051251-0.066270 degrees across +/-0.02, +/-0.09, 0.099 and 0.101 m/s.
Startup tests additionally bound departure from confirmed rest to 100 ms while verifying raw
lead/readiness react on the first new observation. These numbers are model evidence; they do
not quantify physical tracking, camera noise, loaded flywheel recovery or shot accuracy.

The broader checks exposed an old button-test assumption that Y boot always had tracked pose.
Its setup now explicitly checks unknown-pose Y fallback first, then supplies tracked pose/range
for the original chord arbitration assertions. No original arbitration assertions were removed.

Validation: 190 regressions across 27 classes passed across the combined run and
an unchanged isolated native-button rerun, with zero final skipped/errors/failures. The combined
run had 189 passes and one native-button diagnostic failure (expected OUT OF ZONE, actual POSE LOST
after simulated reposition). That same class passed the preceding integration run; it then
passed alone without code, assertion or pose-guard changes. Original failing output is retained
under outputs/sotf-reference-integration-2026-10-19.log. The failing class also recorded stale
Pigeon/drive signals and extensive synchronous simulator warnings. Exact failure-frame motion
telemetry was unavailable, so timing sensitivity is supported without proving the precise cause.
No motion threshold or assertion was widened to hide this result. Offline assemble and devtools
version checks passed. Coverage includes stationary bearing/noise,
small true starts, reversals, stale/repeated frames, clock epochs and source changes, both alliances,
native aiming requests, whole-robot moving shots, held controls, restored RT/Y policy, FMS authority,
manual shots, no-tag carry and loaded-wheel readiness. Independent review found no remaining
concrete blocker. Shot tables, saved trims, motor/heading gains, enable guards and Pigeon mounting
were not changed. No physical deployment was attempted during this offline follow-up.

Filtering reference: https://docs.wpilib.org/en/latest/docs/software/advanced-controls/filters/linear-filter.html .
WPILib documents the phase lag introduced by smoothing; this fix limits filtering to deciding
when a reference may be quiet and preserves immediate measured ballistics.
