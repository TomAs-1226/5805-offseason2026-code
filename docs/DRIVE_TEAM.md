# Numbers: the drive-team card

## Current controls and shift shooting (2026-10-19)

The production pad check found an additional upstream source of snapping: WPILib 2027 Gamepad
defaults each stick axis to a 0.1 deadband. Numbers now sets those wrapper stick deadbands to zero
so its own circular translation and independent turn deadbands apply once. Trigger handling stays
unchanged. A simulated real-pad regression retains the 0.01 sideways component of a 0.8 forward
input and checks both translation components and turn scale exactly once with RB and restore on release.

This section and the live Console controls manifest describe the current build. Older bring-up
notes below contain superseded mappings; use this table at the robot.

| Input | Current behavior |
|---|---|
| Left stick | Field-relative translation, circular 0.02 center deadband; all profiles preserve diagonal angle |
| Right stick | Manual rotation; overrides auto aim while held, keeps shooter spinning; fresh post-turn fix required to feed again |
| RT held | Hub scoring only; pre-spin immediately. Only a reliable FMS inactive shift may wait. Release stops; RT never switches to shuttle |
| Y held | Shuttle only, using the previous wall-side target/backup and live distance when usable; otherwise stationary driver-aimed 8.71 m preset |
| LT held | Normal intake; release stops rollers and leaves carriage out |
| RB held | Boosted intake collection (+1 V, bounded to 9 V before existing 0.96 output scale). Drive/strafe/turn use 70% normal speeds; release restores normal |
| LB held | Intake plus face travel direction; RB can boost it, including reduced turn-rate limits |
| LT + right/left stick click | +0.10/+0.20 inch reach for this deployment; releasing click retains reach until retract/reset |
| A press | Toggle defense: shooter idle and warmup off, feed off, intake retract, full drivetrain cap/current and direct response; localization cameras remain on |
| B tap | Existing timed unjam |
| X held | X-brake |
| D-pad up / left | Retract / held eject |
| D-pad right held | Fixed close force shot (1.42 m), manual aim; existing mechanism readiness still applies |
| Y + D-pad right held | Existing stationary manual shuttle fallback; release stops |
| View press | Reset heading; invalidates existing blind-shot carry |

RT hub feeding uses the current score flight-time table **plus 0.15 s feeder travel**, so the
predicted arrival falls in an active shift. The held trigger never needs a new press at activation.
Only a current reliable FMS schedule can impose that wait: DS/FMS attached, explicit alliance,
valid single-character R/B result, no contradictory winner, and fresh consistent advancing clock.
Missing/malformed/contradictory data, stale/racing clock or invalid flight-time calculation make
the timing gate permissive. This gate never controls robot loading, startup or enable. Pit/non-FMS
bypasses remain. The existing D-pad-right close force shot bypasses timing as a manual fallback;
it retains wheel and hood readiness and uses the fixed 1.42 m shot, not a live long-range solution.
Flight times are inherited estimates;
FMS time has approximately one-second reporting resolution, so actual arrival precision needs
hardware measurement. Pre-spin alone never bypasses pose, heading, hood or speed readiness.

Shuttle restores the previous wall-side primary destination, using its same-side backup when
the primary is obstructed. The existing 0.25 m side hysteresis and path check remain. With usable
pose/range, Y uses the unchanged shuttle RPM/hood tables at live distance, including existing
bounded odometry carry. When pose or range is unavailable, explicitly held teleop Y uses the
existing **8.71 m (28.6 ft)** preset: base 2300 RPM/40 degrees, with saved feed trims still applied.
The driver aims it; auto aim stops in that fallback. Feeding requires freshly measured speed
at most 0.2 m/s, turn rate at most 0.35 rad/s, level chassis and ready wheel/hood. A cached zero-speed
frame is unknown motion, not proof the robot stopped. Restored live data returns through tracked
PREPARE and must reacquire heading/speed/hood before feeding. Release always stops. Neither RT
nor autonomous silently selects this preset. Y wins while held alongside RT; releasing Y can
restore a still-held hub-only RT. Only installed cameras are used; future cameras stay unconfigured.

The new additive `/Catalyst/Numbers/Shooter/ScoreRpmOffset` defaults to **-5 RPM** after all saved
score trims. It affects normal hub score, SOTF, auto hub shots and the close force shot, with no
change to saved measurement knots, hood tune, shuttle RPM, or exact manual practice RPM. Set it
to **0** to undo this batch's trim. Like the other shot settings, edits save atomically after disable
and survive reboot. The updated offline tuner subtracts this offset before saving a successful point,
so saved RPM is not adjusted twice. Legacy baseline files restore their original implicit zero offset.

Aim-control changes suppress only settled reference/feedforward noise; raw ballistic motion and
readiness stay live. Observer delay uses actual command timestamps, and fresh coherent motion is
projected across its bounded known age. Missing gyro/motion remains unknown. Native simulation
validates these control contracts; physical jitter, flight accuracy and traction still require the robot.


The SOTF creep fix (2026-10-19) separates real slow travel from stationary sensor noise. Previously,
measured travel below 0.10 m/s could freeze the aim reference and then catch up in bursts. Quieting
now requires unique, fresh signed wheel/gyro observations over elapsed time; real motion uses the
existing moving bearing band. Raw shot lead and readiness update on every usable observation.
The drive governor also follows the actual live aim turn limit, including RB's reduction.

Next robot check: with normal RT and the right stick centered, shoot stationary, creep left/right,
then reverse and work up toward the existing 0.75 m/s scoring cap. Watch for catch-up turns or gaps
in the stream. In recorded telemetry, Numbers/Aim/ZeroMotionConfirmed should clear during real
travel; ReferenceRateRadps and BallisticRateRadps expose the reference versus physical aim swing.
An interruption's actual RobotManager/BlockedBy still distinguishes heading from wheel/hood/pose.


## Current October 11 controls

Hold RT: normal hub aim and shooting. While RT remains held, the right stick temporarily owns
turning, feeding pauses, and the shooter stays spun up. Release the right stick: auto aim returns;
feeding requires a new usable agreeing tag fix after the manual turn, then the existing brief
odometry carry continues. Let go of RT to stop. Force-shoot keeps its fixed 1.42 m close-shot
settings and manual aiming; it still checks hood/wheel readiness. Scoring translation cap is
0.75 m/s. Saved shot tuning is unchanged.

LT + right-stick click adds 0.10 inch of temporary reach; LT + left-stick click adds 0.20 inch.
Release the clicks and keep LT held: reach stays. Releasing LT stops rollers. Retract, defend,
safe stow, homing, auto or restart restores default reach. Both intake rollers are restored:
left CAN50 and opposed right CAN31 on CAN S4. Collection includes bounded stall recovery;
the 0.65-second scoring stroke stays above the 7-inch retraction floor and roller assistance
continues while SCORE is active. A readiness pause stops the feeding assistance.

Autos: Left/Right deep 1-pass, Left/Right deep 2-sweep, Left/Right trench disruptor,
Center back-and-shoot and Do nothing. See AUTO_ROUTES.md for the matching placed starts.
Leave, Shoot and leave and all shallow choices are removed. Choose a named DS auto or
Selected on dashboard to use the Console chooser.

The original dated card below is retained as history; the controls above supersede its older
speed/force-shoot/intake and hardware-status notes.

One page, for printing. Written 2026-09-29 and brought up to date on 2026-10-04 for the single driver
and the driver's own button map, from the code on the `systemcore` branch, and corrected on 2026-10-06
after the first hardware day (the intake rests in; D-pad up and down are shoot and intake; the flywheel
does not idle). The pad map is `NumbersControls.java`; the rumble and the Menu and D-pad buttons are in
`Numbers.bindControls`. **On the robot so far:** the intake extends and retracts on its button, both
sides together, and a PS5 pad's triggers reached it. Everything else here passes in simulation only. The
shooter has not been tested under command and is not working yet; the drivetrain has not been driven
on the floor.

Numbers has **one driver, one pad, and no operator.**

## Rules

1. **The robot shoots only while the shoot button is held.** Hold RT to shoot at the hub; hold Y to
   shuttle toward our zone. Let go and it stops at once and keeps the Fuel that is left in the hopper.
   There is no stop button: letting go is the stop. Every intake works the same way. The one
   exception is the unjam: a tap of B runs it for about a second and it stops by itself.
2. **Nobody types on the Driver Station laptop while the robot is enabled.** The 2027 Driver Station
   e-stops on the space bar even when its window is not focused.
3. **Use a route with a verified starting mark.** See AUTO_ROUTES.md. Do nothing keeps drive still.
4. **Check the triggers before the robot drives. Shoot (RT) and intake (LT) are on them.** On this
   Driver Station (2027 alpha-6) a PS5 DualSense's triggers never reached the robot when measured on
   another robot (Catalyst X1, 2026-09-14), but on 2026-10-06 they did reach this one
   (`Driver/TriggersSeen` true, L2 reading 0 to 1). This Xbox-style pad's triggers have **not** been
   measured. It depends on the pad and the laptop, so with the ones that will be used, pull each
   trigger and read these on NetworkTables:
   - `/Catalyst/Numbers/Driver/TriggersSeen` must be true.
   - `/Catalyst/Numbers/Driver/LeftTrigger` and `RightTrigger` must move from 0 toward 1. They read -1
     when the triggers are not delivered.

   If they do not arrive, use the fallbacks: **D-pad down is intake and D-pad up is shoot, each while
   held** (added on 2026-10-06 for exactly this). They work whether or not the triggers do. D-pad up and
   down are not free buttons any more, and neither is Menu (rule 6); the only unbound ones left are the
   stick clicks (avoid them; drivers press them by accident).
5. **Switch the robot on with the intake fully stowed and the hood fully down.** That is where it takes
   its zero, with no motion. If it was switched on with either out of place, the pit puts them right and
   runs Bring-up > Zero intake here and Zero hood here; until then the intake or hood may stall and hold
   instead of moving. **After the pit changes the intake's measured travel, power-cycle the robot with
   the intake tucked in**: the count the motors kept is in the old scale, and the intake can read
   inches out while stowed.
6. **The intake rests pulled in**, from the moment the robot is enabled, in every mode. An intake
   button brings it out for as long as it is held. **Menu** (Options on a PS5 pad) switches it between
   resting in and resting out; `/Catalyst/Numbers/IntakeRestsIn` says which. Press it once and the
   intake will sit out with no button down: press it again to put it away.

## The pad

An Xbox-style pad with two back paddles and two small extra bumpers. The paddles send B and X, and the
small bumpers send D-pad right and D-pad left, so the robot cannot tell them apart from those buttons.
The map is the driver's own, chosen 2026-10-04.

| Input | Does |
|---|---|
| Left stick | Drive, field-centric |
| Right stick | Turn. LIGHT/FULL hold heading while you drive; VETERAN starts with assists OFF, without heading hold or bump snapping. Shooting aim and explicitly held intake-facing remain available |
| RT (hold), or D-pad up (hold) | Shoot at the hub, and only the hub. D-pad up is the fallback for a pad whose triggers do not arrive. Outside our zone it waits and the screen says OUT OF ZONE; it never turns into a shuttle by itself. Let go and it stops |
| Y (hold) | Shuttle toward our zone, from anywhere. It never turns into a hub shot by itself |
| LT (hold), or D-pad down (hold) | Intake. D-pad down is the fallback for a pad whose triggers do not arrive |
| LB (hold) | Intake and face: intake runs, and the intake end turns to wherever the left stick points. The robot turns about the intake, so the intake keeps the line you steer and the back swings round behind it. The turn stick still overrides |
| D-pad left, or the small left bumper (hold) | Intake overdrive: the intake runs and gets the battery current the other mechanisms give up |
| RB (hold) | Overdrive: more drive current, same top speed. Not while shooting |
| A (hold) | Eject |
| B, or the back-right paddle (tap) | Unjam for about a second, then it stops by itself. Tap again for another second |
| X, or the back-left paddle (hold) | X-brake |
| View (press) | Reset heading: forward becomes where the robot faces now |
| Menu (press) | Switch the intake between resting pulled in (the start) and resting out |
| D-pad right, or the small right bumper (hold) | Force a shot. Skips every safety check |

While the robot shoots, the aim turns it and the left stick still translates, at most 1.5 m/s scoring
and 4.0 m/s feeding. Let go of RT and the turn and the speed come back to you within about 40 ms.
**The robot does not get ready for a shot by itself unless the assist level is FULL, and the flywheel
never idles:** the wheels stay still until a shot is asked for (`ShooterConfig.IDLE_RPM` is 0, so the
first shot waits for spin-up from a standstill). At OFF and LIGHT nothing spins, turns or slows until
you hold RT; with a full hopper in our zone the cameras
switch to the hub's tags early, which moves nothing. At FULL the robot warms up the way 581's does: a
full hopper in our zone spins the shooter up with no button (nothing is fed), and that warm-up also
aims and applies the 1.5 m/s cap, so letting go of RT there hands the turn back for a moment and the
warm-up takes it again. Your turn stick still wins at once.

### What is not a button any more

| Was | Now |
|---|---|
| Speed limit (100 / 70 / 45%) | The driver profile's speed cap, `/Catalyst/Numbers/Driver/SpeedCap` (0.2 to 1.0). Set it from the laptop or Catalyst Console, or change `DriverPreset` in code |
| Assist level (OFF / LIGHT / FULL) | The driver profile's level. VETERAN starts on OFF; NEUTRAL and NEW_DRIVER start on LIGHT. Change `DriverPreset` in code to change those defaults |
| Homing the hood and the deploy | Gone. Nothing drives into a stop. The zero is taken at power-on, so switch on with the intake stowed and the hood down. If that was not done, the pit runs Bring-up > Zero intake here and Zero hood here |
| We won auto / we lost auto | Gone. When the field does not say who won auto, the robot shoots whenever shoot is held; the driver watches the hub |

There is no second pad: the operator taking the drive and the operator's heading nudge are gone too.

## How much the robot helps

The **assist level** is set by the driver profile (see below), in code. VETERAN starts on OFF;
NEUTRAL and NEW_DRIVER start on LIGHT. It is not on the pad.

| Level | What the robot does |
|---|---|
| OFF | The sticks are untouched: no heading hold, no smoothing. The aim still turns the robot while it shoots; that is the shot, not an assist |
| LIGHT | Heading hold while you drive, and smoothing of launch and stop (a slammed stick ramps the robot instead of jerking it). Needs only the gyro, not the pose |
| FULL | LIGHT, plus the bump snap, the trench centring, and the automatic warm-up for a shot (full hopper in our zone: the shooter spins up, the robot aims and slows to 1.5 m/s with no button). **None of these has been driven on the robot yet.** Try FULL in shadow mode first (see the pit switches) |

The rule everyone should know: **the driver's turn stick always wins, immediately.** Push it past its
deadband and every heading help lets go that same loop. The hold comes back only after the stick has
rested and the robot has stopped rotating. An assist never makes the robot go faster than the driver
asked.

The launch limit is the profile's, lowered to what Physics Core says the carpet and the robot's
stability allow, but never under 4 m/s^2.

## Driver profiles

A profile is a set of numbers for one kind of driver. NEUTRAL runs when nobody chooses.

| Profile | Speed cap | Launch limit | Stop limit | Hold gain | Starts on |
|---|---|---|---|---|---|
| NEUTRAL | 100% | 10 m/s^2 | 12 m/s^2 | 5.0 | LIGHT |
| NEW_DRIVER | 70% | 6 m/s^2 | 9 m/s^2 | 6.0 | LIGHT |
| VETERAN | 100% | 12 m/s^2 | 14 m/s^2 | 4.0 | OFF |

**VETERAN is unassisted manual driving:** no automatic heading hold, bump snap or trench steering.
Its smoothing/hold settings are inactive while assists are OFF. Shooting aim and held LB intake-facing
are still explicit driver actions. VETERAN uses a circular left-stick deadband and shapes the
stick magnitude, preserving diagonal directions instead of flattening the smaller axis. NEUTRAL
and NEW_DRIVER retain their existing per-axis feel and LIGHT assistance; none starts on FULL.
`Numbers/Driver/TranslationShaping` reports RADIAL for VETERAN and PER_AXIS for the other profiles.

To choose one, write its name (any case) to the NetworkTables string `/Catalyst/Numbers/Driver/Profile`.
A name it does not know changes nothing. Choosing a profile writes its numbers into the live knobs, and
sets the assist level to the profile's. The knobs can then be tuned in a session with that driver:

- `/Catalyst/Numbers/Driver/SpeedCap`
- `/Catalyst/Numbers/Driver/AccelLimitMps2`
- `/Catalyst/Numbers/Driver/DecelLimitMps2`
- `/Catalyst/Numbers/Driver/HoldKp`

The topic reads NEUTRAL each time the robot boots. The speed cap is the only speed limit: there is no
button for it.

## Rumble

Each has a switch under `/Catalyst/Numbers/Rumble/`, and `/Catalyst/Numbers/Rumble/Strength` scales all
of them (0 to 1). All of it goes to the one pad.

| Feel | Means |
|---|---|
| Double tap | The robot is shooting |
| Short | The hopper reads full |
| Long | Tip risk is high; or the drive guard is holding the drivetrain (heard once, at the start) |
| Long | A brownout is predicted; or the safety watchdog tripped |

Nothing buzzes for "moving too fast" or "near trench": read the screen for those.

## What the screen says

All under `/Catalyst/`. Catalyst Console does not show the new keys yet; read them in any NetworkTables
client.

**`RobotManager/BlockedBy`** is the first thing holding a shot back, or empty when nothing is.
**`RobotManager/ShootHeld`** is true when the robot sees RT as down.

The driver can fix these:

| It says | Do this |
|---|---|
| MOVING TOO FAST | Slow down |
| STEADY THE STICK | Keep the stick steady. It shows for the first 0.3 s after the sticks move while shooting |
| NEAR TRENCH | Move away from the trench |
| OUT OF ZONE | Move into our zone, or let go of RT and hold Y to shuttle. It shows when the robot is asked to score outside our zone; it waits, and does not switch to feeding by itself |
| STOP TO SHOOT (NO POSE) | Stop. The pose is lost, so the robot shoots only when still |

The rest mean **keep holding the button**; the robot is working on it: HEADING, ROBOT BUMPED, SPIN-UP,
HOOD, POSE NOT TRUSTED, HUB OFF (the hub is off in this shift; it will shoot when it comes on, if RT is
still held), FEED PATH BLOCKED, POSE LOST.

**`Numbers/Localization/Level`**: how far the pose can be trusted.

| Level | Means |
|---|---|
| TRUSTED | A fresh camera fix agrees with the pose. The robot will shoot on it |
| HEALTHY | Good enough to aim and feed |
| DEGRADED | Wheels and gyro only, drifting |
| LOST | Not believed. The robot uses its fallback shot, and shoots only when still |

`Numbers/Localization/Why` says why it is not TRUSTED (for example "no fix 3.1 s", "never seen a tag",
"vision switched off"). The level never changes how fast the driver can go.

- **`Numbers/DriveOwner`**: who holds the sticks now. DRIVER, DRIVER_AIMED (the aim is turning), or AUTO.
- **`HubActivity/WinnerSource`**: who told the robot the auto result. FMS or UNKNOWN (no pad can say it
  now). When UNKNOWN the hub gate stays open, so the robot shoots whenever shoot is held.
  `SIM_DEFAULT` appears only in simulation.
- **`HubActivity/WonAuto`**: WON, LOST or `?`.
- **`Numbers/Assist`**: which field assist steers: NONE, TRENCH or BUMP. Only more than NONE at assist
  level FULL.
- **`Numbers/Shared/*`**: what the shared control decided this loop, and why.
  - `HeadingOwner`: who turns the robot. DRIVER (your turn stick), AIM (the shot), BUMP (squaring to a bump), HOLD (keeping the heading), or NONE.
  - `Authority`: how much of the turn that owner has, 0 to 1. An assist ramps in over about a quarter
    of a second; the driver has 1.
  - `Reason`: a few words on why, for example "holding the heading".
  - `TranslationOwner`: who sets the direction of travel: DRIVER, or TRENCH while it centres the robot.
  - `Profile`, `AssistLevel`: the live profile and level.
  - `AccelLimitMps2`: the launch limit in use (-1 when nothing limits, at level OFF).
  - `PhysicsAccelMps2`: the limit Physics Core says the carpet and the robot allow.
  - `Shadow`: whether shadow mode is on.
- **`Numbers/Shots/ThisMatch`**: roughly how many balls were fired this match (counted at the tower
  sensor; two balls pressed together count as one, so it reads low). Resets when auto starts.
- **`Numbers/Auto/PoseFrom`**: where an auto took its starting pose. VISION (vision's pose stood),
  START POSE (the routine's own), or NOTHING (with the reason).
- **`Deploy/ZeroFrom`, `Hood/ZeroFrom`**: where the intake's and the hood's zero came from. ASSUMED
  STOWED / ASSUMED DOWN is the normal answer at power-on; COUNT KEPT after a code restart; MARKED, MEASURED
  or MEASURING come from the pit.
- **`Deploy/StalledExtending`, `Hood/Stalled`** (and `StallsInARow` for each): true while the intake
  or the hood has stopped pushing because it would not move. It tries again by itself, after 1 s, then
  2, 4, up to 16 s. A stalled hood holds shots at HOOD.

## Pit switches and live settings

Switches are under `/DSOptions/`, on NetworkTables. **Every one is force-written back to its default
each time the robot boots**, so a change made on a dashboard does not survive a reboot.

| Switch | Default | Off means |
|---|---|---|
| `UseTagLimelights` | on | Camera fixes are not fused; the level reads LOST and the fallback shot runs. The escape hatch for a misbehaving camera |
| `UseHubTagMode` | on | While scoring, the cameras no longer narrow to our hub's tags |
| `UseHubState` | on | The hub schedule is ignored |
| `ResetPoseForAuto` | on | An auto never resets the pose to its start pose |
| `PitFunctionality` | off | **Must be OFF on the field.** On, the hub gate is always open and the fallback shot ignores the pose and the robot's motion; it is for bench testing |
| `UseBumpAssist` | on | 581's bump assist is off. On: driving at a bump (faster than 0.5 m/s, within 22.5 degrees), the heading snaps square to it and the driver keeps the speed. It does not slow down; 581 crosses fast on purpose |
| `UseTrenchAssist` | on | Driving at a trench (faster than 0.75 m/s, within 30 degrees), the robot is no longer steered onto its centre line. The driver keeps the speed and the turn either way |
| `AssistShadow` | off | On is shadow mode: the shared control works out its decision and logs it under `Numbers/Shared/`, but the sticks alone drive. For the first minutes of a new assist on the real robot: drive, then read the log to see what it would have done. The aim still turns the robot while it shoots. Turn it off to let the assists act |

The bump and trench switches only matter at assist level FULL; at LIGHT and OFF neither assist runs.
Both assists need the pose at least HEALTHY, act only in teleop, and give way to the aim while it shoots.

There are other switches (`UseCANRange`, `UseTowerSensor`, `DefaultWonAuto`, `UseTeleopTimer`); leave them
at their defaults.

Live tunable: `/Catalyst/Numbers/Driver/TurnDeadband` (default 0.10). A pad's right stick can rest at
0.1 to 0.2, and above this the robot would turn slowly with nobody touching it. Lower it if the driver's pad
rests near zero.

Live tunable: `/Catalyst/Numbers/Shot/SteadyThresholdMps2` (default 3.43, which is 0.35 g). The robot
will not shoot while its averaged acceleration is above it. Raise it if ROBOT BUMPED blocks shots too
often on carpet.


Alliance 7: use the existing Left/Right deep 2-sweep from its matching trench
mark. Both strips now stay on our side of Torbots' midfield sweep; deep 1-pass
shares the first strip. There are no added auto names. See Auto Routes for the
planned corridor and reduced untouched-Fuel reach.
