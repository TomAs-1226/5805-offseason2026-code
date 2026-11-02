# NI Driver Station operation

The deployment default is now the **NI Driver Station** profile. The same build retains the
original FIRST 2027 profile. This compatibility change does not change robot tuning, calibration,
autonomous routes or physical driver button assignments. Physical NI operation is still pending
validation; compilation or protocol compatibility alone does not establish hardware readiness.

The official [Systemcore testing compatibility table](https://github.com/wpilibsuite/SystemcoreTesting/blob/main/README.md#software-compatibility)
lists NI Driver Station support with Systemcore image 14 or later and WPILib 2027 alpha-7 or
later. Its footnote reserves newer features such as OpMode selection and Alerts for the 2027
Driver Station. Check the event's FMS compatibility separately before competition.

## Deploy and select an auto

Run these commands from the Numbers SoCal checkout, with the robot connected and disabled:

```powershell
python tools/deploy.py --offline
```

This selects the NI lifecycle and automatic controller recognition. Open NI Driver Station,
set team 5805, and put the driver's controller in the usual driver slot. Use NI's **Teleop** and
**Autonomous** selections. There is no 2027 OpMode list in this profile.

Choose the desired auto in Catalyst Console and wait for the robot's chooser feedback to agree
before selecting Autonomous in NI and enabling. Console's requested name is routed through the
existing chooser bridge; the robot publishes its resolved selection back. That acknowledgement
establishes the selected routine, not that the routine has started. In NI mode the robot also logs
`Numbers/DriverStation/SelectedAuto` and `Numbers/DriverStation/RunningAuto` separately.

## Quick first-use check

1. Keep NI disabled. Confirm robot communication and the controller's axes/buttons in NI's
   joystick display. Move each stick and trigger separately; ensure they return to neutral.
   Confirm the expected physical stick clicks, bumpers, face buttons and D-pad.
2. In Console telemetry, check `Numbers/DriverStation/Profile` is `ni` and
   `Numbers/Driver/ControllerLayout` is `NI_XBOX` or `NI_PLAYSTATION` as appropriate.
   `Numbers/Driver/TriggersSeen` should be true; LeftTrigger and RightTrigger should read near
   zero at rest and approach one when pressed. A value of -1 means trigger axes are unavailable.
3. On blocks or a clear floor with the robot attended, select Teleop, enable briefly, and check
   low stick motion in each direction, rotation, then the normal held controls. Disable and
   release all controls. This step moves hardware; the preceding disabled input check does not.
4. While disabled, select **Do nothing** in Console and verify the returned selection. Select
   Autonomous in NI, briefly enable, then disable. Confirm the drivetrain stays still and that commands
   stop on disable. Repeat a Teleop-to-disabled transition before attempting a moving auto.

Keep the normal physical controls: RT/R2 scores, LT/L2 intakes, Y/Triangle shuttles, and the existing
bumper, stick-click and D-pad combinations keep their functions. Sony trigger axes are normalized
to the same released-to-pressed range as Xbox. This adapter handles controller layout; it does not
remap the driver's functions.

If automatic detection chooses the wrong layout, redeploy disabled with an explicit choice:

```powershell
python tools/deploy.py --offline --ni-controller xbox
python tools/deploy.py --offline --ni-controller playstation
```

Choose the one matching the physical controller. The default is `--ni-controller auto`.

## FIRST 2027 profile and rollback

To restore the original lifecycle/controller path while retaining current robot code, deploy
disabled with:

```powershell
python tools/deploy.py --offline --driver-station first2027
```

Then use FIRST 2027 Driver Station and its existing OpMode workflow. Named bring-up routines
remain available through that profile. NI Test/Utility is deliberately neutral; it does not select
an implicit calibration or motor test.

To return to NI, deploy disabled with the default command, or explicitly:

```powershell
python tools/deploy.py --offline --driver-station ni
```

`7b400a0` is the recorded baseline before this compatibility implementation if a complete source
rollback is required. Preserve newer work and use a separate worktree for that rollback. A profile
switch does not automatically roll back source, erase calibration or reset tuning.

Implementation: `Main` chooses one lifecycle at startup; `NiDriverStationRobot` owns NI mode
transitions and command cancellation; `CompatibleCommandGamepad` translates NI controller inputs;
`AutoChooserBridge` retains Console selection and feedback. Deployment still requires disabled
state and verifies the running commit, DS profile and controller override. Hardware NI validation
remains outstanding. Offline assembly and independent source review passed; no test suite or physical
NI run was performed for this change.
