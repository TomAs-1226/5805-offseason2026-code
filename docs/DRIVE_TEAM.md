# Numbers: the drive-team card

One page, for printing. Written 2026-09-29 and brought up to date on 2026-09-30 for the shared
control (`PROMETHEUS.md`), and again on 2026-10-04 for hold-to-shoot, from the code on the `systemcore`
branch. The pad map is `NumbersControls.java`; the rumble is in `Numbers.bindControls`. Nothing here
has been tried on the robot yet.

## Rules

1. **The robot shoots only while the shoot button is held.** Hold the driver's L1 to shoot (the
   operator's R1 for a force shot). Let go and it stops at once and keeps the Fuel that is left in the
   hopper. Cross stops it even with L1 still down; after that, let go of L1 and press it again.
2. **Nobody types on the Driver Station laptop while the robot is enabled.** The 2027 Driver Station
   e-stops on the space bar even when its window is not focused.
3. **When anything is in doubt, run "Shoot and leave".** It shoots the preload and drives out. It uses
   only the aim and one drive leg.
4. **Both pads are PS5 DualSenses.** The map follows the layout Catalyst X1 measured for a DualSense on
   the 2027 Driver Station. **L2 and R2 never reached the robot there**, so nothing a match needs is on
   them. Before the event, press every button on the Driver Station's USB page with the pads and laptop
   that will be used, and check each against this card.

## Driver pad

| Input | Does |
|---|---|
| Left stick | Drive, field-centric |
| Right stick | Turn. At rest, the robot holds its heading while you drive. Push it and the turn is yours at once. The aim takes over the turning while L1 is held and the robot shoots; at assist level FULL the bump assist squares it to a bump |
| L1 (hold) | Shoot while held: scores in our zone, feeds anywhere else. Let go and it stops |
| R1 (hold) | Intake |
| not assigned yet (hold) | Intake and face: intake, and the intake end turns to wherever the left stick points. The robot turns about the intake, so the intake keeps the line you steer and the back swings round behind it. The turn stick still overrides |
| Circle (hold) | Eject |
| Cross | Stop shooting or feeding, even with L1 down. Press L1 again to shoot |
| Square (hold) | X-brake |
| R2 (hold) | Overdrive, only if the Driver Station delivers R2. Not while shooting |

While the robot shoots, the aim turns it and the left stick still translates, at most 1.5 m/s scoring
and 4.0 m/s feeding. Let go of L1 and the turn and the speed come back to you within about 40 ms.
**One exception:** with a full hopper in our zone the robot spins the shooter up on its own (no button,
nothing is fed), and that warm-up also aims and applies the 1.5 m/s cap. So letting go of L1 there hands
the turn back for a moment, and then the warm-up takes it again. Your turn stick still wins at once.

## Operator pad

| Input | Does |
|---|---|
| Options | Take the drive / give it back. The driver's intake, eject and shoot keep working |
| Create | Driver speed limit: 100%, 70%, 45%, then round again |
| Cross | We won auto |
| Circle | We lost auto |
| D-pad up | Forward is where the robot faces now (reset heading) |
| D-pad left | Less help: assist level down (FULL, LIGHT, OFF). One, two or three buzzes for OFF, LIGHT, FULL |
| D-pad right | More help: assist level up (OFF, LIGHT, FULL). Same buzzes |
| Right stick | Nudge the heading while the driver drives. Once the operator has taken the drive, it is the turn stick |
| R1 (hold) | Force a shot while held. Skips every safety check. The driver's L1 does not keep it going |
| Triangle (hold) | Unjam while held. Let go and it stops |
| Square | Home the hood and the deploy |
| L1 (hold) | The intake gets the current |

Cross and Circle count only when the field has not said who won auto. Once the field has said, they are ignored.
The speed limit never slows the operator, and it goes back to 100% each time teleop starts.

## How much the robot helps

The operator sets the **assist level** on the D-pad. It starts on LIGHT (see the profiles below).

| Level | What the robot does |
|---|---|
| OFF | The sticks are untouched: no heading hold, no smoothing. The aim still turns the robot while it shoots; that is the shot, not an assist |
| LIGHT | Heading hold while you drive, and smoothing of launch and stop (a slammed stick ramps the robot instead of jerking it). Needs only the gyro, not the pose |
| FULL | LIGHT, plus the bump snap and the trench centring. **Neither has been driven on the robot yet.** Try FULL in shadow mode first (see the pit switches) |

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
| VETERAN | 100% | 12 m/s^2 | 14 m/s^2 | 4.0 | LIGHT |

**Every profile starts on LIGHT**, because FULL's two assists have not run on the robot. The operator
raises it from the pad.

To choose one, write its name (any case) to the NetworkTables string `/Catalyst/Numbers/Driver/Profile`.
A name it does not know changes nothing. Choosing a profile writes its numbers into the live knobs, and
sets the assist level to the profile's. The knobs can then be tuned in a session with that driver:

- `/Catalyst/Numbers/Driver/SpeedCap`
- `/Catalyst/Numbers/Driver/AccelLimitMps2`
- `/Catalyst/Numbers/Driver/DecelLimitMps2`
- `/Catalyst/Numbers/Driver/HoldKp`

The topic reads NEUTRAL each time the robot boots. The operator's speed limit (Create) is not part of a
profile: it goes back to 100% each time teleop starts.

## Rumble

Each has a switch under `/Catalyst/Numbers/Rumble/`, and `/Catalyst/Numbers/Rumble/Strength` scales all
of them (0 to 1).

| Feel | Pad | Means |
|---|---|---|
| Triple tap | Both | The drive was handed over or handed back (operator Options) |
| 1, 2 or 3 buzzes | Operator | Driver speed limit is now 100%, 70% or 45% |
| 1, 2 or 3 buzzes | Operator | Assist level is now OFF, LIGHT or FULL (D-pad left / right) |
| Long, about a second into teleop | Operator | Nobody knows who won auto. Press Cross (won) or Circle (lost) |
| Double tap | Driver | The robot is shooting |
| Short | Operator | The hopper reads full |
| Long | Driver | Tip risk is high; or the drive guard is holding the drivetrain (heard once, at the start) |
| Long | Both | A brownout is predicted; or the safety watchdog tripped |

Nothing buzzes for "moving too fast" or "near trench": read the screen for those.

## What the screen says

All under `/Catalyst/`. Catalyst Console does not show the new keys yet; read them in any NetworkTables
client.

**`RobotManager/BlockedBy`** is the first thing holding a shot back, or empty when nothing is.
**`RobotManager/ShootHeld`** is true when the robot sees L1 as down.

The driver can fix these:

| It says | Do this |
|---|---|
| MOVING TOO FAST | Slow down |
| STEADY THE STICK | Keep the stick steady. It shows for the first 0.3 s after the sticks move while shooting |
| NEAR TRENCH | Move away from the trench |
| OUT OF ZONE | Move into our zone. It shows when the robot is asked to score outside it (in teleop the robot then switches to feeding by itself) |
| STOP TO SHOOT (NO POSE) | Stop. The pose is lost, so the robot shoots only when still |

The rest mean **keep holding the button**; the robot is working on it: HEADING, ROBOT BUMPED, SPIN-UP,
HOOD, POSE NOT TRUSTED, HUB OFF (the hub is off in this shift; it will shoot when it comes on, if L1 is
still held), DEPLOY STOWED, FEED PATH BLOCKED, POSE LOST.

**`Numbers/Localization/Level`**: how far the pose can be trusted.

| Level | Means |
|---|---|
| TRUSTED | A fresh camera fix agrees with the pose. The robot will shoot on it |
| HEALTHY | Good enough to aim and feed |
| DEGRADED | Wheels and gyro only, drifting |
| LOST | Not believed. The robot uses its fallback shot, and shoots only when still |

`Numbers/Localization/Why` says why it is not TRUSTED (for example "no fix 3.1 s", "never seen a tag",
"vision switched off"). The level never changes how fast the driver can go.

- **`Numbers/DriveOwner`**: who holds the sticks now. DRIVER, DRIVER_AIMED (the aim is turning),
  OPERATOR, OPERATOR_AIMED, or AUTO.
- **`HubActivity/WinnerSource`**: who told the robot the auto result. FMS, OPERATOR (Cross or Circle pressed),
  or UNKNOWN. When UNKNOWN the hub gate stays open. `SIM_DEFAULT` appears only in simulation.
- **`HubActivity/WonAuto`**: WON, LOST or `?`.
- **`Numbers/Assist`**: which field assist steers: NONE, TRENCH or BUMP. Only more than NONE at assist
  level FULL.
- **`Numbers/Shared/*`**: what the shared control decided this loop, and why.
  - `HeadingOwner`: who turns the robot. DRIVER (your turn stick), OPERATOR (the operator's nudge),
    AIM (the shot), BUMP (squaring to a bump), HOLD (keeping the heading), or NONE.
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

Live tunable: `/Catalyst/Numbers/Driver/TurnDeadband` (default 0.20). A DualSense's right stick rests at
0.1 to 0.2, and above this the robot would turn slowly with nobody touching it. Lower it if the driver's pad
rests near zero.

Live tunable: `/Catalyst/Numbers/Shot/SteadyThresholdMps2` (default 3.43, which is 0.35 g). The robot
will not shoot while its averaged acceleration is above it. Raise it if ROBOT BUMPED blocks shots too
often on carpet.
