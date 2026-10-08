# Numbers: handoff, 2026-10-08

For the agent that takes this robot over. Written at the end of three days on the robot (2026-10-06 to
2026-10-08) by the agent that did the work. Everything here was read from the repo or the robot unless
it says otherwise. `AGENTS.md` at the root has the rules and the traps; this page is the state.

## Where it stands

| | |
|---|---|
| Branch | `systemcore`, pushed to GitHub at `85dffd9` (2026-10-08). The commit that adds this page follows it. |
| On the robot | `df8a416` (2026-10-07), as last read from it. **Nothing after that has been deployed:** the robot was off the network on 2026-10-08. `python tools/deploy.py` says which commit the robot runs. |
| Tests | the whole suite passed at `85dffd9` (`devtools gradle -- build`, 6 min 11 s) |
| Library | Catalyst `2.0.0-rc.4-a6`, local Maven only. Reviewed on 2026-10-08, nothing found that needed a change. |
| First competition | about 2026-10-09 |

**The next session on the robot follows `docs/SHOP_PLAN.md`, top to bottom.** It is written so that a
person can run it without an agent.

## The robot, as measured

- **CAN, read from the devices** (the ids and names in Tuner X are the truth):
  - `can_s2` drivetrain: FL steer 11 / drive 12 / encoder 19; FR 14 / 15 / 16; BL 20 / 21 / 22;
    BR 17 / 18 / 13; Pigeon 23.
  - `can_s0`: flywheel 30, 31, 32, 33 (33 leads); floor 25, 26 (the conveyor); transport 24, 27 (the
    feeder; read from the device names, not confirmed by Thomas).
  - `can_s3`: intake extension 38, 39. X44 motors **without a Pro licence**, so each runs its own voltage
    position loop (`Deploy.PRO_LICENSED = false`).
  - `can_s1`: hood 29, hopper CANrange 42.
  - Intake roller motors are **not wired**. Their ids in `Constants` are still the plan's.
- **Device firmware is 2026** (Talons 26.3.0.0), which is what Phoenix 26.50.0-alpha-1 wants. Do not
  flash 26.70.
- **Drivetrain:** zeroed with the bevels facing inside; directions passed on blocks. Ratio 7.67 and
  wheel radius 1.97 in are the team's numbers. Slip current is still 581's 120 A. No floor driving has
  been recorded.
- **Intake extension:** 19.27 motor rotations of travel, measured by hand. Lengths cover 85 % of it, so
  "out" stops short of the hard stop on purpose. Stowed is 5.0 in, out is 11.8 in.
- **Hood:** 42.0 degrees of travel above its stop, measured by hand; it stops 2 degrees short of the top.
- **Hopper CANrange:** 0.62 to 0.66 m with the hopper empty.
- **Neither the intake nor the hood homes.** Both take their zero at power-on: hood down, intake in.
- **Shooter Limelight:** not set up. `Constants.Vision.SHOOTER` holds another team's mount numbers,
  marked as a placeholder. The steps are in the shop plan.

## Written but never run on the robot

Everything from `66ef62e` onward. In order of how much it matters:

1. **Flywheel gains.** `KP` 14 to 3, peak current 200 A to 80 A / -40 A (`ShooterConfig`). From a
   recording in which the wheel hunted between 18 and 38 rps and pulled the battery to 9.3 V, and from
   arithmetic, not from a test. At `KP = 3` the feedforward has about 2.5 A of room inside the 50 RPM
   gate, so the wheel is likelier to sit above its speed than below. The cure is `KS`, not the gain.
2. **The intake shuffle while shooting** (`HopperManager.shuffleLengthInches`): in to 7.5 in every
   stroke, out a quarter less each time, one second a stroke. Thomas's design.
3. **A stow that stops short of the Fuel:** with Fuel aboard (CANrange under 0.55 m) the intake comes in
   to 7.5 in, not 5.0. The 0.55 m threshold is a guess.
4. **The fifteen fixes of the game-day review** (`85dffd9`; the commit message lists them). The ones that
   change what a driver sees: no shot is blocked by a stowed intake; before anything has placed the
   pose the robot shoots its fixed 2.79 m shot and counts as inside its own zone; pit and setup switches
   do nothing when the field is attached; the four routines ported from 581 are off the list.
5. **The four sweep autos.** Simulator only. Shallow about 18.2 s, deep about 19.9 s.

## Waiting on Thomas

- Is a Fuel sensor wired in the tower on SmartIO 0? `UseTowerSensor` defaults on. With no sensor it has
  to default off in `config/DSOptions.java`.
- If the camera is not proven by the end of the next session, `UseTagLimelights` defaults off in code
  before the robot leaves. A camera with a wrong mount moves the pose mid-match.
- Which motors turn the intake rollers, and on which bus.
- Is the sweep autos' start pose legal, and where does the Fuel sit in the neutral zone (the paths
  assume x from 7.36 to 9.18 m)?
- Should disabling the robot clear defend mode? Today it does not.

## Decided, and why

These look like oversights and are not. Ask before reversing one.

- **Shooting only while held.** Thomas's rule. Letting go is the stop.
- **One driver, one pad.** The map is `NumbersControls.java` and `docs/controller-map.png`. D-pad up
  and down double the triggers for a pad whose triggers do not arrive.
- **The intake rests in.** 581's rested out, which slid it out on enable.
- **Flywheel idles at 250 RPM** (Thomas, 2026-10-07).
- **Autos:** start sideways in the trench mouth with the intake toward the hub; out through the trench;
  the turn back toward the hub is finished before the centre line; back over the bump sideways; shoot
  while moving to the trench mouth; the second pass goes further toward the middle of the field. Four
  routines: left or right, shallow or deep. Earlier shapes were rejected by the coach from the
  drawings in `docs/autos/`; after changing a path, run `SweepPathsTest` and `TrenchBumpAutoSimTest`,
  regenerate the drawings and show them.
- **An auto that loses its path stops** where it is and waits for teleop (`Numbers/Auto/Lost`).
- **Without a camera fix the second sweep goes over the bump**, not through the trench.
- **The centre-line rule is "enforced loosely"** (Thomas). The shallow sweep's margin was left as it is.
- **The hub-shift clock restarts when teleop is re-enabled.** Left alone on purpose.
- **Physics Core's speed scaling is not applied** on this robot: its confidence bands stepped the sticks.

## Pages that are out of date

- `README.md`: the status paragraph and the op mode table were brought up to date on 2026-10-08. Its
  "Before this drives a real robot" section is the plan from before the first hardware day.
- `docs/BRING_UP.md` and `docs/WIRING.md` were corrected on 2026-10-06 and not since. For CAN ids trust
  `Constants.java` and the device list from the robot.
- `docs/DRIVE_TEAM.md`: its opening paragraph still says the shooter does not work. The button rules
  under it are current.

## Recordings

`recordings/2026-10-07/` has three runs from the robot (flywheel, hood, battery, loop time). The folder
is git-ignored: it exists on this laptop only. Record every session with `tools/record.py`; a recording
is how the flywheel fault was found.
