# Numbers: the drive-team card

One page, for printing. Written 2026-09-29 from the code on the `systemcore` branch. The pad map is
`NumbersControls.java`; the rumble is in `Numbers.bindControls`. Nothing here has been tried on the
robot yet.

## Rules

1. **Nobody types on the Driver Station laptop while the robot is enabled.** The 2027 Driver Station
   e-stops on the space bar even when its window is not focused.
2. **When anything is in doubt, run "Shoot and leave".** It shoots the preload and drives out. It uses
   only the aim and one drive leg.
3. **The map below assumes an Xbox-layout pad.** A DualSense on the 2027 Driver Station has been
   measured on Catalyst X1 to deliver no triggers, and its system buttons sit on different indexes. The
   driver could then neither intake nor shoot. Numbers' pads have **not been measured**: do that before
   the event, on the pads and laptop that will be used (BRING_UP step 12 only says to check them; this
   repo has no press-test tool, so it must be measured by hand on the Driver Station's USB page).

## Driver pad

| Input | Does |
|---|---|
| Left stick | Drive, field-centric |
| Right stick | Turn. The aim takes over the turning while the robot shoots |
| Left trigger | Shoot: scores in our zone, feeds anywhere else |
| Right trigger (hold) | Intake |
| Left bumper (hold) | Eject |
| B | Stop shooting or feeding |
| X (hold) | X-brake |
| Right bumper (hold) | Overdrive: full speed, the drive gets the current. Not while shooting |

While the robot shoots, the aim turns it and the left stick still translates, at most 1.5 m/s scoring
and 4.0 m/s feeding.

## Operator pad

| Input | Does |
|---|---|
| Start | Take the drive / give it back. The driver's intake, eject and shoot keep working |
| Back | Driver speed limit: 100%, 70%, 45%, then round again |
| A | We won auto |
| B | We lost auto |
| D-pad up | Forward is where the robot faces now (reset heading) |
| Right bumper | Force a shot. Skips every safety check |
| Y | Unjam |
| X | Home the hood and the deploy |
| Left bumper (hold) | The intake gets the current |

A and B count only when the field has not said who won auto. Once the field has said, they are ignored.
The speed limit never slows the operator.

## Rumble

Each has a switch under `/Catalyst/Numbers/Rumble/`, and `/Catalyst/Numbers/Rumble/Strength` scales all
of them (0 to 1).

| Feel | Pad | Means |
|---|---|---|
| Triple tap | Both | The drive was handed over or handed back (operator Start) |
| 1, 2 or 3 buzzes | Operator | Driver speed limit is now 100%, 70% or 45% |
| Long, about a second into teleop | Operator | Nobody knows who won auto. Press A or B |
| Double tap | Driver | The robot is shooting |
| Short | Operator | The hopper reads full |
| Long | Driver | Tip risk is high; or the drive guard is holding the drivetrain (heard once, at the start) |
| Long | Both | A brownout is predicted; or the safety watchdog tripped |

Nothing buzzes for "moving too fast" or "near trench": read the screen for those.

## What the screen says

All under `/Catalyst/`. Catalyst Console does not show the new keys yet; read them in any NetworkTables
client.

**`RobotManager/BlockedBy`** is the first thing holding a shot back, or empty when nothing is.

The driver can fix these:

| It says | Do this |
|---|---|
| MOVING TOO FAST | Slow down |
| STEADY THE STICK | Keep the stick steady. It shows for the first 0.3 s after the sticks move while shooting |
| NEAR TRENCH | Move away from the trench |
| OUT OF ZONE | Move into our zone. It shows when the robot is asked to score outside it (in teleop the robot then switches to feeding by itself) |
| STOP TO SHOOT (NO POSE) | Stop. The pose is lost, so the robot shoots only when still |

The rest mean **keep holding the button**; the robot is working on it: HEADING, ROBOT BUMPED, SPIN-UP,
HOOD, POSE NOT TRUSTED, HUB OFF (the hub is off in this shift; it will shoot when it comes on),
DEPLOY STOWED, FEED PATH BLOCKED, POSE LOST.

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
- **`HubActivity/WinnerSource`**: who told the robot the auto result. FMS, OPERATOR (A or B pressed),
  or UNKNOWN. When UNKNOWN the hub gate stays open. `SIM_DEFAULT` appears only in simulation.
- **`HubActivity/WonAuto`**: WON, LOST or `?`.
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

`UseBumpAssist` (on by default) caps the drive at 1.5 m/s while the robot is tilted more than 6 degrees
from its own level, until it has been level for 0.3 s. It works in teleop only, and it learns "level" while
the robot is disabled, so disable the robot on flat carpet, not on a bump. Turn it off if the robot slows for
no reason: `/Catalyst/Numbers/Bump/Capped` and `/Catalyst/Numbers/Bump/TiltDeg` show why.

There are other switches (`UseCANRange`, `UseTowerSensor`, `DefaultWonAuto`, `UseTeleopTimer`); leave them
at their defaults.

Live tunable: `/Catalyst/Numbers/Shot/SteadyThresholdMps2` (default 3.43, which is 0.35 g). The robot
will not shoot while its averaged acceleration is above it. Raise it if ROBOT BUMPED blocks shots too
often on carpet.
