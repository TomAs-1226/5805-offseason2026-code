# Bringing Numbers up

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

Tools, on the laptop (`pip install pyntcore` once): `python tools/preflight.py` (go / no-go, read-only),
`python tools/deploy.py` (deploys, then proves the robot runs this commit), `python tools/record.py`
(records every enabled stretch to `recordings/`) and `python tools/run-report.py <file>`.

---

## 1. Set the team number, and ask the drivetrain bus what it is

There is no CANivore on Numbers, so there is nothing to install. All five CAN buses are Systemcore's
own (`can_s0` to `can_s4`), one constant each in `Constants.java`; step 3 lists what is on which. The
wiring, the terminators and the power channels are in `docs/WIRING.md`, not here.

1. Open the Systemcore web UI from a laptop on the robot's network and set the team number to **5805**.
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
as FAIL** with the list of drivetrain placeholders - expected, and the list the rest of this page
works down. If the robot program is not running at all, the Driver Station log says why: a CAN id
claimed twice on one bus stops the program at boot with a `CANConflictException` naming both devices.

## 3. Assign the CAN ids to the plan

The plan is `Constants.java`; `Constants.canPlan()` lists every device and `CanPlanTest` checks it.

| Bus | Devices |
|---|---|
| `can_s2` (drivetrain) | Pigeon 2 id 2; front-left drive 30, steer 34, CANcoder 11; front-right 31, 35, 12; back-left 32, 36, 13; back-right 33, 37, 14 |
| `can_s0` (shooter) | shooter top-right 23 (the leader), top-left 22, bottom-left 20, bottom-right 21; feeder top 40, bottom 41; hood 42 |
| `can_s1` (sensor) | hopper CANrange 43; the power board, only if `Power.PDH_PRESENT` is set (it is off) |
| `can_s3` (intake) | intake left 26, right 27; conveyor top 24, bottom 25 |
| `can_s4` (extender) | deploy leader 38, follower 39 |
| SmartIO | tower sensor on port 0 (581's DIO 9 does not exist on Systemcore, which has SmartIO 0-5) |

There are 21 motors: 8 on the drivetrain, 13 on the mechanisms. Each bus is its own id space.

**What is still a guess.** The motor ids are 5805's own, from the motor tracking sheet. The sheet gives
a pool of ids per role and does not say which motor is on which corner or side, so the drivetrain ids
are in ascending order and may be wrong. The CANcoder ids and the Pigeon's are not on the sheet (it
tracks motors) and are still 581's numbers. The sheet gives Numbers no hood and no feeder motors, so
those three were moved to 40-42, clear of the shooter; Numbers may not have them, and they may read as
absent on the robot. The CANrange's 43 is ours. **DriveGuard refuses to drive until each drivetrain id
has been confirmed with Find motor** (step 4) and its `wiring(...)` replaced with the number.

`can_s2` is the one Systemcore bus with an SPI controller to itself, which is why the drivetrain has it;
`can_s0`+`can_s1` share a controller and `can_s3`+`can_s4` share another. Moving any bus is one line in
`Constants`. Set each device's id - and a name, which Tuner X then shows - in Tuner X.

**Read:** after a reboot, the preflight's `motors` line says all 21 answer (8 drivetrain, 13
mechanism), and the Driver Station log shows no `CANConflictException`. Hood, feeder top and feeder
bottom (40-42) are the ones that may be missing; if so, say so before anyone changes the code.

## 4. Check every id with Find motor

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
- A **mechanism leader** (intake left 26, conveyor top 24, feeder top 40, hood 42, shooter top-right 23): the verdict says what positive output should do - the
  intake rollers pull fuel in, the conveyor carries fuel toward the feeder, the feeder pushes fuel up
  into the shooter, the hood's angle rises, the flywheel spins the shooting way. The other way means the
  inversion in that mechanism's config is wrong.
- A **follower** (intake right 27, conveyor bottom 25, feeder bottom 41, shooter 20, 21 and 22): identity only - and it stops following once run alone, so
  **restart the robot code** before running that mechanism.
- The **deploy** (38, 39) is refused: its two motors are one mechanism and one side alone racks it. It
  is checked in step 9. CANcoders, the Pigeon and the CANrange are not motors: Blink them in Tuner X.

When an id is confirmed, replace its `wiring(...)` / `placeholder(...)` in `Constants` with the
number, and `DRIVETRAIN_BUS` likewise once the bus is confirmed.

**Read:** once every drivetrain id and the bus are literals, `/Catalyst/Numbers/DriveGuard/Blocking`
no longer lists any `Drivetrain.*` name.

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

Put the measured coupling and drive ratio into `TunerConstants` (`COUPLING_RATIO`, `DRIVE_GEAR_RATIO`)
as literals. The defaults are 581's (X1 set, 10T: 7.67 and 5.4, on both of their bots), and the speed
at 12 V follows the ratio.

## 6. Zero the wheels

Robot on blocks, **disabled**. Line all four wheels up straight ahead, **bevel gears all on the robot's
left**. Then either choose **Bring-up > Zero wheels here** and enable (the mode holds the drivetrain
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
practice bot's `true`). A wheel pointing the wrong way is the zero (step 6) or the module map (step 5).

## 8. Wheel radius

On carpet, room to spin. **Bring-up > Wheel radius calibration**: three turns in place.

**Read:** `/Catalyst/Calibration/WheelRadius/CorrectedRadiusInches` and `PercentChange` (the
preflight prints both). A few percent from 2.0 in is tread wear: put the measurement in
`WHEEL_RADIUS_IN`. More than 15% is not wear - the drive ratio is wrong; go back to step 5.

## 9. Slip current

Front bumper square against a wall, modules straight. **Bring-up > Slip current** ramps the drive
voltage slowly until a wheel breaks traction, then stops (0 V on every way out).

**Read:** `/Catalyst/Calibration/SlipCurrent/Result` ("Wheels slip at N A ... set M A") and `Snippet`.
Put M into `kSlipCurrent` in `TunerConstants` - Phoenix caps the drive stator current there so the
wheels never spin on carpet. "stopped: a wheel turned at ... A" means the robot was rolling, not held.

The four **SysId** modes (group SysId) characterise the drive for gains, if wanted; the data lands in
the robot's log.

## 10. Mechanisms, one at a time

1. **Directions**: Find motor (step 4) on each mechanism leader - intake 26, conveyor 24, feeder 40,
   hood 42 (move the hood to mid-travel by hand first), shooter 23 - and compare with what the verdict
   says positive should do. Restart the robot code after probing any follower.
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
3. **Until it is measured, and when the zero is wrong.**
   - The intake **will not move at all** until its travel has been measured: an error alert says so, the
     pre-drive System check has a line "Intake travel measured", and `/Catalyst/Deploy/Calibrated`
     reads false. The hood, unmeasured, runs 581's range (11 to 45 deg); measured, its top is this
     robot's own top less a degree, never above 45.
   - Once measured, the code's lengths (5.0 in stowed to 11.8 in out, 581's numbers) are laid over the
     measured travel, a margin inside each physical end, and each motor controller is given soft limits
     it enforces itself.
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
4. **Sensors**: the tower sensor (`/Catalyst/HopperManager/TowerSensorDebounced` follows fuel at the
   tower) and the hopper CANrange (`/Catalyst/HopperManager/IsFull` when full; the threshold is a
   TODO in `Numbers`).

Nothing homes on the first enable, and nothing drives into a stop. The zero is taken at power-on, with no
motion, from where the intake and the hood are then (steps 2 and 3 above), and a mechanism moved by hand
while the robot is disabled is followed. There is no homing button on the pad.

## 11. Current limits

The stator limits are 581's, in each mechanism: intake 75 A, conveyor and feeder 50, hood 40, the
shooter's in `ShooterConfig`, the deploy's torque current +100 / -35 A; the drive's is `kSlipCurrent`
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

1. **Bring-up > System check**: every device answering, battery above 12 V, the three cameras
   publishing, no drivetrain placeholder left, Physics Core with a fix, then one second forward at half
   a metre a second with every wheel moving. **Read:** `/Catalyst/SystemCheck/Numbers pre-drive/Ready`
   true (Console's pre-match card).
2. `python tools/preflight.py` says **GO**.
3. Check the pad on the Driver Station's USB page. There is one: an Xbox-style pad with two back
   paddles (they send B and X) and two small bumpers (they send D-pad right and left), bound through
   `CommandGamepad`. Press every button and check it against the map in `docs/DRIVE_TEAM.md` (also on
   `/Catalyst/Controls/.manifest`, Console's Drivers panel).
   **The triggers first.** Shoot (RT) and intake (LT) are on them, and a PS5 DualSense's triggers never
   reached the robot on this Driver Station (Catalyst X1, 2026-09-14). This pad's have not been
   measured. With the pad and laptop that will be used, pull each trigger and check
   `/Catalyst/Numbers/Driver/TriggersSeen` is true and `/Catalyst/Numbers/Driver/LeftTrigger` and
   `RightTrigger` move from 0 toward 1 (they read -1 when the triggers are not delivered). If they do
   not arrive, shoot and intake are dead: the driver must pick two other buttons (D-pad up, D-pad down
   and Menu are free).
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

The three Limelights carry 581's names, placeholder addresses (10.58.5.11-13) and 581's measured mounts,
converted to the NWU transform Catalyst takes (Y left; a camera tilted up has a negative pitch). Compare
`/Catalyst/Vision/<camera>/RobotToCamera` with where the cameras really are, set each camera's name on
its own web page to match `Constants.Vision`, and give each the 2026 welded field map. A camera still on
Limelight OS 2026 reads the side and pitch signs the other way: the pose it reports is confidently
wrong, not an error, so compare the cameras with each other after the first drive.
