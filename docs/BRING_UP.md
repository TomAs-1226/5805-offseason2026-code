# Bringing Numbers up

**October 8 update:** use `docs/SHOP_PLAN.md` for today's alpha7 sequence and software pins.
There is one rear shooter Limelight and no SmartIO Fuel sensor; CANrange 42 supplies bulk
occupancy in place of 581's tower sensor. Physical autonomous testing is deferred to October 9.
Console shot/intake settings now save separately in `numbers-tuning.properties` while disabled;
calibration remains in `numbers-setup.properties`. Today's confirmed rubber test-wheel radius is
1.98 in (0.050292 m), already applied to source. Remeasure when the competition WCP tread wheels
are fitted. Earlier dated measurements below are historical.

The hardware-day checklist, in order. Each step says what to do and what to read to know it worked.
Do them in this order: every step leans on the ones before it, and the robot enforces the order where
it matters.

**The robot refuses to drive until the drivetrain is measured.** While any drivetrain CAN id, wheel
zero, drive ratio, coupling ratio or wheel radius is still a placeholder, the Drive mode and every auto
hold the drivetrain uncommanded and say why on the Driver Station, the console and
`/Catalyst/Numbers/DriveGuard/Message`. The bring-up modes that move the drivetrain to measure it
(wheel directions, wheel radius, slip current, SysId, the system check's drive step) run once the
wiring and the wheel zeros are settled. Find motor and Zero wheels run any time: they are how those get
settled. Every placeholder left is listed on `/Catalyst/Numbers/Placeholders`.

Where things are set:

| What | Where |
|---|---|
| CAN ids, buses, SmartIO port, cameras, chassis | `src/main/java/frc/robot/Constants.java` |
| Ratios, wheel radius, slip current, inversions, gains | `src/main/java/frc/robot/TunerConstants.java` |
| Wheel zeros (measured by the robot) | `/home/systemcore/numbers-setup.properties` on the Systemcore |
| Intake and hood travel (measured by hand, step 10) | The same file: `Mechanisms.DEPLOY_TRAVEL_MOTOR_ROTATIONS` and `Mechanisms.HOOD_TRAVEL_DEG` |
| Live settings: stick deadband and curve, rumble, the Find motor id | Catalyst Console's tunables, or any NetworkTables client, under `/Catalyst/Numbers/` |

A placeholder is cleared by replacing its `wiring(...)`, `calibration(...)` or `placeholder(...)` call
with the measured number; the wheel zeros clear themselves when stored.

**Where the robot stood at the end of the first hardware day, 2026-10-06.** The steps below say what
each one found; in short:

- The drivetrain ids, the drivetrain bus and ten of the thirteen mechanism ids were read from the
  devices themselves (step 3). The drive ratio (7.67) and the wheel radius (1.97 in) were given by the
  team and entered as literals; the by-hand ratio measurement (step 5) and the wheel-radius
  calibration (step 8) were **not** run. The slip current is still 581's 120 A placeholder (step 9).
  The wheels were zeroed and the wheel directions passed on blocks (steps 6 and 7). The robot was not
  driven on the floor. The drive guard is clear.
- The intake extension was measured by hand and runs, without a Pro licence (step 10).
- Not answering on any bus: the intake rollers, the hood, the hopper CANrange and the three
  Limelights. For these the code still holds the plan, not the robot.
- The shooter was not tested under command and the team says it is not working yet: it is the next
  session's job. The flywheel no longer warm-idles (`ShooterConfig.IDLE_RPM` is 0), so the wheels stay
  still until a shot is asked for.
- The Systemcore's team number still read 0 when the day ended (step 1).

Tools, on the laptop (`pip install pyntcore` once): `python tools/preflight.py` (go / no-go, read-only),
`python tools/deploy.py` (deploys, then proves the robot runs this commit), `python tools/record.py`
(records every enabled stretch to `recordings/`) and `python tools/run-report.py <file>`.

---

## 1. Set the team number, and ask the drivetrain bus what it is

There is no CANivore on Numbers, so there is nothing to install. All five CAN buses are Systemcore's
own (`can_s0` to `can_s4`), one constant each in `Constants.java`; step 3 lists what is on which. The
wiring, the terminators and the power channels are in `docs/WIRING.md`, not here.

1. Open the Systemcore web UI from a laptop on the robot's network and set the team number to **5805**.
   It was still 0 at the end of 2026-10-06, so this has not been done.
2. Ask the robot whether the drivetrain bus came up as CAN FD:
   `CatalystCANBus.of("can_s2").isFD()` (`Constants.DRIVETRAIN_BUS` is `can_s2`). Systemcore's chips can
   do FD, but the shipped OS is expected to bring the buses up as classic CAN 2.0, so `false` is the
   likely answer. Phoenix takes the odometry rate from the bus: 250 Hz on FD, 100 Hz on CAN 2.0, and it
   says nothing either way. The wiring is the same for both. `docs/WIRING.md` section 4a has what each
   answer means. Write the Systemcore OS image number in the build log while you are there.

**Read:** the team number shows as 5805 in the web UI, and `isFD()` has an answer written down.
Whether Systemcore terminates its own buses, and whether the power plan fits, are not settled here:
`docs/WIRING.md` sections 2 and 4c cover them, and section 8 lists what is still unverified.

## 2. Deploy, and read the preflight

`python tools/deploy.py` (it refuses while the robot is enabled). Then `python tools/preflight.py`.

**Read:** deploy ends with `robot runs <commit>`. The preflight connects, and reports the **drive guard
as FAIL** with the list of drivetrain placeholders - expected on a robot that has not been through the
steps below, and the list the rest of this page works down. (By the end of 2026-10-06 the drive guard
was clear.) If the robot program is not running at all, the Driver Station log says why: a CAN id
claimed twice on one bus stops the program at boot with a `CANConflictException` naming both devices.

## 3. Read the CAN ids off the devices

The plan is `Constants.java`; `Constants.canPlan()` lists every device and `CanPlanTest` checks it.
**The team's rule: the names and ids set in Tuner X are the source of truth.** Devices are never
renumbered to suit the code; the code follows the robot.

The table is what the robot showed on 2026-10-06, read from the devices themselves. The last three
rows are plan, not robot.

| Bus | Devices |
|---|---|
| `can_s2` (drivetrain, 13 devices) | Pigeon 2 id 23, named "Gyro"; front-left steer 11, drive 12, CANcoder 19; front-right steer 14, drive 15, CANcoder 16; back-left steer 20, drive 21, CANcoder 22; back-right steer 17, drive 18, CANcoder 13 |
| `can_s0` (shooter, "the backpack": 8 Talons answered) | flywheel top-right 33 (the leader), top-left 30, bottom-left 31, bottom-right 32; conveyor top 26, bottom 25; feeder top 24, bottom 27 |
| `can_s3` (intake) | deploy leader 38, follower 39 (answered) |
| `can_s1`, `can_s4` | nothing answered on either |
| Plan only: `can_s3` | intake rollers left 26, right 27 (`Constants.INTAKE_BUS`) |
| Plan only: `can_s0` | hood 42 |
| Plan only: `can_s1` | hopper CANrange 43; the power board, only if `Power.PDH_PRESENT` is set (it is off) |
| SmartIO | tower sensor on port 0 (581's DIO 9 does not exist on Systemcore, which has SmartIO 0-5) |

There are 21 motors in the plan: 8 on the drivetrain, 13 on the mechanisms. 18 answered: the 8 drivetrain
motors and 10 mechanism motors (4 flywheel, 2 conveyor, 2 feeder, 2 deploy). Each bus is its own id
space. There is no device on `can_s4` and none is planned: `Constants.EXTENDER_BUS` is `can_s3` now,
because that is where the two intake gearbox motors are.

**How each device was named.**

- The drivetrain: each device's name in Tuner X says its corner. The steer motors are Talon FX
  "vers. F" (Kraken X44), the drive motors "vers. C" (X60).
- The shooter: "Flywheel left/right upper/lower" are the four flywheel motors. The code's leader is
  the top-right one (`SHOOTER_TOP_RIGHT`, 33).
- The conveyor and the feeder: the Talons are named "Top Floor" 26, "Bottom Floor" 25, "Top Transport"
  24 and "Bottom Transport" 27. The code reads **Floor as its conveyor and Transport as its feeder**.
  That is the programmer's reading of the names; the team has not confirmed it.
- The deploy: both gearbox motors are named "Right Intake Gearbox" in Tuner X, so which of 38 and 39 is
  the left and which the right is not known. They are Kraken X44s and are **not Pro-licensed** (step 10).

**What the robot did not show.** The intake rollers, the hood motor, the hopper CANrange and the three
Limelights did not answer on any bus. Their ids and buses are the plan, still marked `placeholder(...)`
in `Constants`: the intake rollers (26 and 27 on `can_s3`), the hood (42 on `can_s0`) and the CANrange
(43 on `can_s1`). The two bus constants `INTAKE_BUS` and `SENSOR_BUS`, which the unconfirmed devices sit
on, are plain placeholders. They no longer hold the drivetrain back.

**Firmware found:** Talons 26.3.0.0, CANcoders 26.1.1.0, Pigeon 26.1.0.0. The robot code builds against
Phoenix 26.50.0-alpha-1, which uses the latest 2026 device firmware (CTRE's changelog). The 26.70.x
firmware is for the alpha-7 stack: **do not flash it on this robot.**

**Reading every device without Tuner X.** The Systemcore's Phoenix diagnostics server lists them:

```
curl "http://10.58.5.2:1250/?action=getdevices"
```

It returns JSON with the bus, ID, Name, Model, CurrentVers and IsPROLicensed of each device. The
`canbus=` parameter is ignored (the reply covers every bus); the self-test needs Tuner X.

`can_s2` is the one Systemcore bus with an SPI controller to itself, which is why the drivetrain has it;
`can_s0`+`can_s1` share a controller and `can_s3`+`can_s4` share another. Moving any bus is one line in
`Constants`. Set each device's id - and a name, which Tuner X then shows - in Tuner X.

**Read:** the diagnostics listing above (or Tuner X) shows the devices in the table, and the Driver
Station log shows no `CANConflictException`. Do not expect the preflight's `motors` line to say all
21 answer: the intake rollers and the hood did not on 2026-10-06 (18 of 21 are on the buses). Say so
before anyone changes the code if a device in the first three rows goes missing.

## 4. Check the ids with Find motor

On 2026-10-06 the drivetrain ids were **confirmed from the device names in Tuner X, not with Find
motor**, and the drivetrain bus and ids are literals in `Constants` now. Find motor is still how to
confirm a motor's direction (step 10) and the ids that did not answer once they do. One trap: Find
motor takes an id with no bus, and where the plan has the same id twice it runs the first Talon
listed. Ids 26 and 27 are in the plan twice (the planned intake rollers on `can_s3`, and the conveyor
top 26 and feeder bottom 27 on `can_s0`), so asking for 26 or 27 finds the intake rollers, never the
conveyor or the feeder motor.

With the robot **on blocks**:

1. Set `/Catalyst/Numbers/Setup/FindMotorId` to the id (Console: Tunables, Bring-up; or any
   NetworkTables client).
2. On the Driver Station, choose **Bring-up > Find motor** and enable. It runs that one Talon at 1.5 V
   for one second, with the managers paused and every other mechanism neutral.
3. Read the verdict: `/Catalyst/Numbers/FindMotor/Verdict`, also a Driver Station alert.

**What each verdict should say:**

- A **steer** id: it turned the module the plan names, e.g. "turned the FrontLeft module ... it is that
  module's STEER motor - matches the plan". "MISMATCH" means the id and the plan disagree: fix the id.
- A **drive** id: a wheel spun and no module turned. Check it was the wheel the verdict names.
- A **mechanism leader** (intake left 26, conveyor top 26, feeder top 24, hood 42, shooter top-right 33): the verdict says what positive output should do - the
  intake rollers pull fuel in, the conveyor carries fuel toward the feeder, the feeder pushes fuel up
  into the shooter, the hood's angle rises, the flywheel spins the shooting way. The other way means the
  inversion in that mechanism's config is wrong. (See the trap above for 26.)
- A **follower** (intake right 27, conveyor bottom 25, feeder bottom 27, shooter 30, 31 and 32): identity only - and it stops following once run alone, so
  **restart the robot code** before running that mechanism.
- The **deploy** (38, 39) is refused: its two motors are one mechanism and one side alone racks it. It
  is checked in step 10. CANcoders, the Pigeon and the CANrange are not motors: Blink them in Tuner X.

When an id that was a plan is confirmed, replace its `placeholder(...)` in `Constants` with the
number. The names and ids in Tuner X win: if a device is not where the code says, change the code.

**Read:** with every drivetrain id and the bus literals, `/Catalyst/Numbers/DriveGuard/Blocking`
no longer lists any `Drivetrain.*` name (true at the end of 2026-10-06).

## 5. The module map and the ratios, by hand

The robot **disabled** (the drivetrain coasts while disabled, so the modules turn by hand).

1. Turn one module by hand about a quarter turn and let go. Do each module in turn. With the robot on
   the floor the carpet holds the wheel, which the coupling measurement needs; on blocks, hold the
   wheel's tread still while turning the module.
2. Reset `/Catalyst/Numbers/Setup/ResetDriveTurns` (set it true), then roll one wheel **exactly ten
   turns** by hand with its module held straight.

**Read**, under `/Catalyst/Numbers/Setup/`:

- `ModuleCheck/<module>` says **OK** for all four (`ModuleCheck/Verified` = 4). MISMATCH names the
  motors that actually moved - a motor or an encoder on the wrong module.
- `ModuleCheck/<module>/SteerSense` says OK. REVERSED means the steer loop would spin that module on
  enable: check the encoder id first, then `kSteerMotorInverted`.
- `Modules/<module>/SteerRatio` reads about 12.1 (every X2 variant).
- `Modules/<module>/CouplingRatio` and `ImpliedPinionTeeth`: the coupling is 54 / pinion teeth, so
  5.40 is a 10T pinion, 4.91 an 11T, 4.50 a 12T.
- `Modules/<module>/DriveRatioIfTenTurns` after the ten turns is the drive ratio. With the pinion
  known it names the kit (WCP Swerve X2 ratios, 10T / 11T / 12T): X1 set 7.67 / 6.98 / 6.39, X2 set
  6.82 / 6.20 / 5.68, X3 set 6.48 / 5.89 / 5.40, X4 set 5.67 / 5.15 / 4.73.

Put the measured coupling and drive ratio into `TunerConstants` (`kCoupleRatio`, `kDriveGearRatio`)
as literals. The values there are 581's (X1 set, 10T: 7.67 and 5.4, on both of their bots), and the
speed at 12 V follows the ratio.

**Not run on 2026-10-06.** The team gave the drive ratio as 7.67 (X1 set, 10T pinion, coupling 5.4) and
it was entered as a literal; the by-hand measurement above was not done, so the ratio is the team's
word and not the robot's. Do the measurement once the robot is on blocks again.

## 6. Zero the wheels

Robot on blocks, **disabled**. Line all four wheels up straight ahead, **bevel gears all INSIDE,
toward the robot's centreline**. (That is how this robot was zeroed on 2026-10-06, and the wheel
directions then passed with the existing inversions; the facing is part of the zero, so use the same
one every time.) Then either choose **Bring-up > Zero wheels here** and enable (the mode holds the drivetrain
uncommanded while it zeroes), or, still disabled, set `/Catalyst/Numbers/Setup/ZeroWheels` true from
the laptop.

**Read:** `/Catalyst/Numbers/Setup/ZeroResult` lists four offsets and no FAILED;
`Setup/Encoders/<module>Deg` all read about 0; the four `*_OFFSET_ROT` names leave
`/Catalyst/Numbers/Placeholders` at once. The offsets are stored on the robot and applied at every
boot; delete a line from `/home/systemcore/numbers-setup.properties` to measure it again, and bump
`Constants.SETUP_REVISION` whenever a module is moved or rebuilt - a module's offset goes with the
module, not the corner.

## 7. Wheel directions, on blocks

**Bring-up > Wheel directions (on blocks)**, enabled. It drives robot-centric at a walking pace:
forward, then left, then turning left, a second and a half each, pausing between.

**Read:** `/Catalyst/Numbers/Setup/WheelDirections` says what every wheel should be doing in each
phase: FORWARD - all four pointing ahead, the tops of the wheels rolling toward the front; LEFT - all
pointing left; TURNING LEFT - all square to the centre, as if spinning counter-clockwise from above. A
wheel rolling the wrong way has its side's drive inversion wrong: `kInvertLeftSide` /
`kInvertRightSide` in `TunerConstants` (581's two bots disagree on the right side; the default is their
practice bot's `true`). On 2026-10-06 forward, left and counter-clockwise all passed on blocks with the
existing inversions, so they stand. A wheel pointing the wrong way is the zero (step 6) or the module map (step 5).

## 8. Wheel radius

On carpet, room to spin. **Bring-up > Wheel radius calibration**: three turns in place.

**Read:** `/Catalyst/Calibration/WheelRadius/CorrectedRadiusInches` and `PercentChange` (the
preflight prints both). The current source is 1.98 in for today's rubber test wheels, confirmed by
Thomas on October 8. Apply a revised rolling measurement in `kWheelRadius` in `TunerConstants` and
rebuild; remeasure after fitting competition WCP tread wheels. A change greater than 15% calls for
a gearing/module check; return to step 5 before trusting that result.

**Not run on 2026-10-06.** The wheel radius, 1.97 in, was given by the team and entered as a literal;
the calibration mode has not run, so it is the team's number and not a measurement.

## 9. Slip current

Front bumper square against a wall, modules straight. **Bring-up > Slip current** ramps the drive
voltage slowly until a wheel breaks traction, then stops (0 V on every way out).

**Read:** `/Catalyst/Calibration/SlipCurrent/Result` ("Wheels slip at N A ... set M A") and `Snippet`.
Put M into `kSlipCurrent` in `TunerConstants` - Phoenix caps the drive stator current there so the
wheels never spin on carpet. "stopped: a wheel turned at ... A" means the robot was rolling, not held.
Not run yet: `kSlipCurrent` is still 581's 120 A placeholder.

The four **SysId** modes (group SysId) characterise the drive for gains, if wanted; the data lands in
the robot's log.

## 10. Mechanisms, one at a time

1. **Directions**: Find motor (step 4) on each mechanism leader - intake 26 (planned, did not answer),
   conveyor 26 (see step 4's trap), feeder 24, hood 42 (planned; move it to mid-travel by hand first),
   shooter 33 - and compare with what the verdict says positive should do. Restart the robot code after
   probing any follower. None of this was done on 2026-10-06: the shooter was not tested under command
   and the team says it is not working yet, which is the next session's job.
2. **Measure the travel, by hand, once.** Nothing drives into a stop any more, so the robot learns how
   far the intake and the hood travel from a person moving them. The robot takes its zero at power-on,
   so switch it on with the intake fully stowed and the hood fully down. Then:
   - Robot **disabled**, intake stowed, hood down. Set `/Catalyst/Numbers/Setup/MeasureTravel` true
     (Catalyst Console: Tunables, Bring-up). Both mechanisms go loose (coast).
   - Slide the intake fully out and back in. Move the hood fully up and back down. Only the two
     extremes count; order and repeats do not matter.
   - Set `MeasureTravel` false.

   **Read:** `/Catalyst/Numbers/Setup/Travel/Status`, and `Setup/Travel/Intake` and `Setup/Travel/Hood`
   for each one. Each travel that looks like a full one is saved to `numbers-setup.properties` (the two
   keys in the table at the top), used at once, and the zero is put exactly where the mechanism was left.
   A travel that does not look full is refused with the reason and nothing is saved.
   It refuses to run while the robot is enabled, and enabling the robot ends it.

   This is also the direction check the old homing steps gave, for free. Started stowed and down, if the
   count goes **down** as the intake comes out (or as the hood is raised), that motor's direction is
   wrong: it says so and saves nothing. Fix the inversion and measure again. If the intake's two sides
   did not count alike it also says so and saves nothing. Redo the measurement whenever a rack, a stop
   or a hood part is changed.

   **On 2026-10-06 the intake was measured: 19.27 motor rotations end to end (38.5 rack teeth).** The
   first measurement counted down, so both motors' `Inverted` values in `Deploy` were swapped before
   the measurement that counted. The hood was not measured: its motor did not answer.
3. **Until it is measured, and when the zero is wrong.**
   - The intake **will not move at all** until its travel has been measured: an error alert says so, the
     pre-drive System check has a line "Intake travel measured", and `/Catalyst/Deploy/Calibrated`
     reads false. The hood, unmeasured, runs 581's range (11 to 45 deg); measured, its top is this
     robot's own top less a degree, never above 45.
   - Once measured, the code's lengths (5.0 in stowed to 11.8 in out, 581's numbers) are laid over
     **85%** of the measured travel (`Deploy.EXTEND_SHARE`), so "fully out" stops about six rack teeth
     short of the printed outer stop. The team asked for this. Each motor controller is given soft
     limits it enforces itself.
   - **Trap: after any change to the length scale, the count is in the old scale.** A new travel
     measurement applied by a deploy, or a change to `EXTEND_SHARE`, rescales the lengths, but the
     count the Talons kept through the code restart is still in the old scale: on 2026-10-06 the
     robot read 5.7 in while fully stowed. **Power-cycle the robot with the intake tucked in** (or run
     **Bring-up > Zero intake here**) before enabling.
   - **It runs without a Pro licence.** The two intake gearbox motors are not Pro-licensed, so
     `Deploy.PRO_LICENSED` is `false`: each Talon runs its own voltage position loop to the same
     length, capped at 3 V, with its gains in volts. Through Phoenix's `DifferentialMechanism` the
     motors accepted every request and moved nothing; the cause was never confirmed. With licences,
     setting `PRO_LICENSED` true goes back to torque-current control through the differential
     mechanism (untested on this robot). The team confirmed on the robot that the intake extends and
     retracts on its button, both sides together.
   - **The intake rests pulled in**, from the first loop, in every mode. 581's hopper rests deployed,
     which slid the intake out on enable with no button down. An intake button still brings it out
     while held. **Menu** (Options on a PS5 pad) switches between resting in and resting out;
     `/Catalyst/Numbers/IntakeRestsIn` shows which.
   - **Readouts** for the extension under `/Catalyst/Deploy/`: `LeaderInches`, `FollowerInches`,
     `LeaderAmps`, `FollowerAmps` and `PhoenixMechanism`, beside `LengthInches` and `GoalInches`.
   - **Read** where each zero came from: `/Catalyst/Deploy/ZeroFrom` and `/Catalyst/Hood/ZeroFrom`
     say ASSUMED STOWED / ASSUMED DOWN (taken at power-on), COUNT KEPT (the motor controller kept its
     power through a code restart), MARKED STOWED / MARKED DOWN, MEASURED or MEASURING.
   - If the robot was switched on with the intake out or the hood up, the zero is wrong. It will stall
     instead of breaking. Put the intake fully stowed and the hood fully down, then run **Bring-up >
     Zero intake here** or **Bring-up > Zero hood here**. They drive nothing into a stop, but after
     **Zero intake here** the intake extends as soon as the hopper asks: hands clear. They say what they
     did on `/Catalyst/Numbers/Setup/Homing`.
   - **Stall cut-out.** A motor that pushes and does not move for a quarter of a second stops pushing
     and holds, then tries again after 1 s, then 2, 4, up to 16 s; a move that arrives resets it. On the
     intake this applies to extending only (retracting squeezes fuel on purpose). **Read:**
     `/Catalyst/Deploy/StalledExtending` and `Deploy/StallsInARow`, `/Catalyst/Hood/Stalled` and
     `Hood/StallsInARow`. A stalled hood is not "at goal", so shots wait on HOOD.
4. **Sensor**: CANrange 42 supplies bulk occupancy. `TowerSensorDebounced` is a legacy topic
   name for that occupancy input, not a separate sensor or individual-shot counter. Validate empty,
   Fuel-aboard (0.55 m) and full (0.090 m) readings and freshness; invalid data cannot claim Fuel aboard.

Nothing homes on the first enable, and nothing drives into a stop. The zero is taken at power-on, with no
motion, from where the intake and the hood are then (steps 2 and 3 above), and a mechanism moved by hand
while the robot is disabled is followed. There is no homing button on the pad.

## 11. Current limits

The stator limits are 581's, in each mechanism: intake 75 A, conveyor and feeder 50, hood 40, the
shooter's in `ShooterConfig`, the deploy's 50 A stator and 18 A supply, and while it runs unlicensed a
3 V cap on its voltage loop (its torque current +100 / -35 A applies only once `PRO_LICENSED` is true);
the drive's is `kSlipCurrent`
(step 9), steer 60 A.

The **supply** limits change with what the robot is doing: `frc.robot.power.PowerManager` is 581's power
manager, their `PowerManagerState` table as data (`PowerState`). RobotManager asks for a state on every
transition (idle, scoring, scoring far past 3.0 m, beast mode in the last 5 s, feeding, feeding far past
8.5 m), the autos ask for 581's intake states, and two held buttons lay one over it: overdrive (driver's
right bumper: the drive 70 A, everything else cut) and intake overdrive (D-pad left, or the small left
bumper: the intake 85 A).
Outside overdrive the drive stays at 40 A in every state, as 581's comp bot actually does (their code
means to vary it, but a misplaced conditional means their comp bot never does). The writes run on a
background thread, followers included.

**Read:** `/Catalyst/PowerManager/Target` and `Applied` agree a moment after each change;
`ApplyFailures` stays 0 (a failed write is retried every second, and `LastFailure` names the load).

**Read:** with the Drive mode's mechanism buttons (it still holds the drivetrain until step 12's
constants are all measured), run each mechanism under load: no breaker trips, and
`/Catalyst/Brownout/PredictedVoltage` stays well clear of the brownout line. Health alerts for motor
temperature appear under `/Catalyst/Health/`.

## 12. Then drive

1. **Bring-up > System check**: every device answering, battery above 12 V, the rear shooter camera
   publishing, no drivetrain placeholder left, Physics Core with a fix, then one second forward at half
   a metre a second with every wheel moving. **Read:** `/Catalyst/SystemCheck/Numbers pre-drive/Ready`
   true (Console's pre-match card).
2. `python tools/preflight.py` says **GO**.
3. Check the pad on the Driver Station's USB page. There is one: an Xbox-style pad with two back
   paddles (they send B and X) and two small bumpers (they send D-pad right and left), bound through
   `CommandGamepad`. Press every button and check it against the map in `docs/DRIVE_TEAM.md` (also on
   `/Catalyst/Controls/.manifest`, Console's Drivers panel).
   **The triggers first.** Shoot (RT) and intake (LT) are on them. A PS5 DualSense's triggers never
   reached the robot on this Driver Station in September (Catalyst X1, 2026-09-14), but on
   2026-10-06 a DualSense's triggers **did** reach the robot here (`Driver/TriggersSeen` true, L2 read
   0 to 1). It depends on the pad and the laptop, so check anyway: with the pad and laptop that will be
   used, pull each trigger and check `/Catalyst/Numbers/Driver/TriggersSeen` is true and
   `/Catalyst/Numbers/Driver/LeftTrigger` and `RightTrigger` move from 0 toward 1 (they read -1 when
   the triggers are not delivered). If they do not arrive, use the fallbacks added on 2026-10-06:
   **D-pad down is intake and D-pad up is shoot, each while held.** (D-pad up and down are therefore
   no longer free; Menu is the intake rest in/out switch, step 10, so it is not free either.)
   With nobody touching the pad, `/Catalyst/Numbers/Driver/TurnDeadband` (0.20) must be above the right
   stick's rest reading, or the robot turns slowly on its own.

While RobotManager prepares or takes a shot - and, at assist level FULL only, while it warms up by
itself for one - **the aim turns the robot** (the shooter faces
backward, so the back points at the hub) and the left stick still translates, held to 581's shot speed
caps: 1.5 m/s scoring, 4.0 m/s feeding. `/Catalyst/Numbers/Aim/Turns` off gives the turn back to the
driver; the shot still waits for the heading. The heading gain (`Aim/Kp`, X1's 6.0) and turn-rate limit
(`Aim/MaxRateRadps`, 3.0) were tuned on Catalyst X1, which is much lighter: they are the first things to
tune, on the Console's Tunables page. Catalyst Console shows the aim on its field tile (chevrons turn
blue when a ball fed now would land).

4. **Drive** mode, enabled. **Read:** `/Catalyst/Numbers/DriveGuard/DriveAllowed` true. Physics Core
   no longer scales the sticks (its recommendation is published as `/Catalyst/Numbers/SpeedScale`
   only). It does bound the acceleration: `/Catalyst/Numbers/Shared/AccelLimitMps2` and
   `DecelLimitMps2` are the launch and braking limits in use, the driver preset's lowered to what the
   model allows. `/Catalyst/Numbers/Localization/Level` shows whether a camera has placed the robot. The
   assist level is the driver preset's (`DriverPreset`; every preset starts on LIGHT), changed in code and
   not on the pad; `docs/DRIVE_TEAM.md` has the rest.
5. **The first hard launch, read once.** Push the stick fully forward from rest, then let go.
   `/Catalyst/Physics/Quality/Reason` must stay `nominal` (or name vision, with the cameras off) and
   `/Catalyst/Physics/Disturbance/Fraction` must stay small. If it reads `wheel slip` on every launch
   with the wheels plainly gripping, the Pigeon's X and Y are not the robot's: check
   `Chassis.PIGEON_MOUNT_YAW_DEG` against how the Pigeon is really mounted. If the wheels really do
   spin, that is step 9 (slip current), not this.

## Vision, when the cameras are on

Read `/Catalyst/Swerve/PhoenixClockOffsetMs` once and write it in `docs/NOTES.md`. It is how far
Phoenix's clock is from the robot's. The library converts camera timestamps by it since 2.0.0-rc.4-a6,
so vision fuses whatever it reads; the number only says whether vision on the earlier library was being
fused at all (near 0: yes; seconds or more: no).

No Limelight answered on 2026-10-06. Numbers has only the rear shooter camera at 10.58.5.11;
Thomas accepted 581's measured rear mount as the initial transform on October 8,
converted to the NWU transform Catalyst takes (Y left; a camera tilted up has a negative pitch). Compare
`/Catalyst/Vision/<camera>/RobotToCamera` with where the cameras really are, set each camera's name on
its own web page to match `Constants.Vision`, and give each the 2026 welded field map. A camera still on
Limelight OS 2026 reads the side and pitch signs the other way: the pose it reports is confidently
wrong, not an error, so compare the cameras with each other after the first drive.
