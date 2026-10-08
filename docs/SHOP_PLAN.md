# Shop plan: last session before the competition

Written 2026-10-07 after the second day on the robot. Work down the list in order; each step says what
"good" looks like and what to do if it is not. Nothing here needs the next step to be finished first
except where it says so.

## Before power

- A fresh battery. One flywheel spin-up took a tired one to 9.3 V on 2026-10-07.
- Hood all the way down, intake all the way in. That is where both take their zero.
- Robot square to the field, facing away from the driver station. The heading comes from the gyro alone,
  and this is the direction it calls "forward".

## 1. Deploy and record (5 min)

    python tools/deploy.py
    python tools/record.py

Good: `robot runs <commit>` matches `git log -1`, and the recorder says `recording each enable`.

Then, once, copy the robot's stored measurements to the laptop. That one file holds the wheel zeros and
the intake and hood travel; without it the robot refuses to drive until the wheels are zeroed again.

    scp systemcore@10.58.5.2:/home/systemcore/numbers-setup.properties docs/numbers-setup.backup.properties

Do not leave `tools/record.py` running on the laptop that goes to the field.

## 1b. Tower sensor (2 min)

The code expects a Fuel sensor in the tower, on SmartIO port 0. Watch
`/Catalyst/HopperManager/TowerSensorDebounced` and put a hand, then a Fuel, in front of it.

- It changes with the hand: good, nothing to do.
- There is no sensor, or it never changes: tell Claude. The default has to be switched off in code
  (a Driver Station switch goes back to its default at every restart). Left on with no sensor, the
  feeder either creeps Fuel into the idling flywheel or never stages any.

## 2. Flywheel (20 min) — the one untested change

The speed loop's gain went from 14 to 3 and its current from 200 A to 80 A, from arithmetic, not from
the robot.

- Enable, nothing held. Good: wheels at 250 RPM, steady.
- Stand still, hold RT for 5 s. Good: the wheels reach the shot speed and stay within 50 RPM of it, the
  state reads `FALLBACK_SCORE` (or `SCORE` once the camera works) without blinking, battery stays
  above 11 V.
- Read `Shooter/VelocityRPS` minus `Shooter/SetpointRPS` while it holds. Within 0.8 (that is 50 RPM)
  either way is good.
- Outside that, the screen says `SPIN-UP` and it will not shoot. It is more likely to sit **above** the
  speed than below. The cure is the feedforward, not the gain: change `KS` in `ShooterConfig` by 3 times
  the error (sitting 1.0 high: lower `KS` by 3) and deploy. There is no live knob for the flywheel.
- If it hunts again: lower `KP` to 2 and deploy.

## 3. Intake shuffle with Fuel (10 min)

Hold RT with Fuel in the hopper. Four numbers under `/Catalyst/Numbers/Hopper/`, all live, and back at
these values when the robot code restarts (so the ones that work go into the code before leaving):

| Number | Now | Meaning |
|---|---|---|
| `ShuffleInInches` | 7.5 | how far in it comes every stroke (5.0 is fully in) |
| `ShuffleShrinkPerStroke` | 0.75 | each stroke out is this much of the last |
| `ShuffleSecondsPerStroke` | 1.0 | time per stroke; 0 holds it in |
| `FuelAboardBelowMeters` | 0.55 | the hopper sensor reading under which there is Fuel aboard |

With Fuel in the hopper, press D-pad up. Good: the intake stops at 7.5 in and
`HopperManager/StowHeldOffFuel` reads true. If it goes all the way in, read
`Numbers/Hopper/CanRangeMeters` and set `FuelAboardBelowMeters` just above it.

## 4. Shooter Limelight (45-60 min)

Everything about scoring on the move and the autos' moving shot waits on this. Without a pose the robot
only shoots the fixed-distance fallback shot, standing still.

1. **Power and cable.** A Limelight 4 is an Ethernet camera to the Systemcore, not a USB one. Check its
   fuse and that its link light is on.
2. **Find it.** `http://10.58.5.2:4810/api/cameras` lists every Limelight the Systemcore can see. If the
   list is empty, use Limelight Hardware Manager (shortcut on the Desktop).
3. **Set it up on its own web page** (port 5801):
   - team number 5805
   - hostname `shooter`, so it publishes as `limelight-shooter`
   - static address 10.58.5.11, mask 255.255.255.0, gateway 10.58.5.1
   - save, then **power-cycle the camera**. A camera left on automatic addressing never connects.
4. **Field map.** Upload `~/dev/_reference/limelight/FRC2026_WELDED.fmap`. A camera without it reports
   every tag as the centre of the field.
5. **Pipeline.** AprilTag, 36h11, 3D on, MegaTag2.
6. **Mount.** Measure from the centre of the robot on the floor to the lens: how far back, how far to
   the side, how high, and how many degrees it is tilted up. The code holds another team's numbers
   (12.64 in back, on the centreline, 16.16 in up, 20 degrees up, facing backward) marked as a
   placeholder. Four numbers into `Constants.Vision.SHOOTER`, then deploy.
7. **Check.**
   - `python tools/preflight.py --camera 10.58.5.11` : every camera line PASS.
   - Robot at a spot measured with a tape from a tag. Good: the pose is within 10 cm.
   - Spin the robot on the spot. Good: the pose stays put. If it walks in a circle the mount numbers are
     wrong; if it is mirrored, the side or pitch sign is.
   - Read `/Catalyst/Swerve/PhoenixClockOffsetMs` once and write it in `docs/NOTES.md`.

No field tags at the shop: one printed 36h11 tag with the right id at the right height is enough for
the taped-spot check.

**If the camera is not proven by the end of the session, it gets switched off in code before the
robot leaves** (`UseTagLimelights`; a Driver Station switch does not survive a restart). A camera with a
wrong mount moves the robot's idea of where it is to the wrong place, mid-match, and the aim and the
autos follow it. Without a camera the robot still plays: see "No camera" below.

## 5. Shots with a pose (30 min)

From about 2 m, 3 m and 4 m in front of the hub, hold RT. One number to adjust:
`/Catalyst/Numbers/Shooter/RpmTrim` (1.0 = the tables as they are; 1.05 = 5 % faster). If one distance is
right and another is not, it is the table and not the trim: note the distances and what happened.

## 6. Autos (45 min)

Only after step 4. Order: **Left shallow** on Blue, then Right shallow, then a deep one.

- Set the robot on its mark: sideways in the trench mouth, bumper on the starting line, intake toward
  the hub side. Someone on the disable key.
- After each run, `Numbers/Auto/PoseFrom` says whether it started from the camera or the mark.
- Without a camera fix the second pass goes over the bump instead of through the trench. That is by
  design.
- Shallow takes about 18 s. Deep takes about 20 s: its last second of shooting is cut off.

## No camera: what the robot does

- **RT** is one fixed shot, standing still: 2.79 m from the centre of the hub to the centre of the
  robot. Find that spot on the practice field and give the driver a landmark for it. After a sweep
  auto it uses the distance the wheels have kept instead, which drifts as the match goes on.
- **Sweep autos** start from their mark, so set the robot down exactly, square to the trench. They make
  each shot standing at the end of the leg (1.5 to 3 s) instead of on the move, the second pass goes
  over the bump, and it is dropped if the first took too long.
- **D-pad right**, held, is the shot that ignores every check.

## 7. Driver time

Whatever is left. The pad map is `docs/controller-map.png`.

## At the event

- Power on with the hood down, the intake in, and the robot where it will start.
- **Only the four sweep autos, Leave, Shoot and leave, and Do nothing are offered.** The other team's four
  routines are gone from the list: as ported they drove into the trench wall.
- **Leave drives 1.5 m the way the intake points.** Never from the sweep placement (sideways in a
  trench): it goes into the wall. Shoot and leave is for a robot set down with its back to the hub.
- An auto that is held up (a path takes over 7 s) stops where it is and waits for teleop.
- Run `python tools/preflight.py` before each match. `drive guard` must PASS.

## Still to settle

- Is the start pose legal as drawn?
- Where the Fuel sits in the neutral zone (the paths assume x 7.36 to 9.18 m).
- Intake roller motors are not wired: only the floor turns while the intake comes in.
- The Systemcore's team number read 0 on 2026-10-06.
- Drive slip current is still the 120 A placeholder.
