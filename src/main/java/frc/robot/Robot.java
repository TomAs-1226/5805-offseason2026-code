package frc.robot;

import frc.lib.catalyst.fieldlab.FieldLabOpMode;
import frc.lib.catalyst.logging.CatalystLog;
import frc.lib.catalyst.fieldlab.TestCampaign;
import frc.robot.fieldlab.NumbersCampaigns;
import frc.lib.catalyst.opmode.CatalystOpMode;
import frc.lib.catalyst.opmode.CommandOpMode;
import frc.lib.catalyst.sysid.SysIdRoutine;
import frc.robot.autos.AutoRoutines;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.system.DataLogManager;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.Teleop;
import org.wpilib.opmode.Utility;

/**
 * The op modes the Driver Station lists for Numbers.
 *
 * <p>Every annotated class in this file appears on the 2027 Driver Station under its group. They
 * are registered by OpModeRobot's constructor, which scans this package; calling {@code
 * addAnnotatedOpModeClasses} here as well would register each one twice. Names are capped at 32
 * characters, groups at 12 and descriptions at 64 by WPILib's compiler plugin.
 *
 * <p>All the wiring lives in {@link Numbers}; this file only says which of it each mode runs. The
 * drive guard lives there too: a mode that would move the drivetrain on placeholder constants is
 * refused, loudly, when it starts.
 */
public class Robot extends OpModeRobot {

  static final Numbers ROBOT = new Numbers();

  public Robot() {
    // A log file on the robot: every NetworkTables value Catalyst and Numbers publish, and the Driver
    // Station's own state and joysticks, to /home/systemcore/logs (or a USB stick's logs folder).
    // WpilogSink has already started DataLogManager (see Numbers); this adds the Driver Station.
    DataLogManager.start();
    DriverStation.startDataLog(DataLogManager.getLog());
    // Advisory only. Neither findings nor a diagnostic exception may gate startup or enable.
    AdvisoryPreflight.run();
  }

  @Override
  public void robotPeriodic() {
    ROBOT.periodic();
  }

  @Override
  public void simulationPeriodic() {
    // maple-sim has no WPILib 2027 build yet, so the drivetrain simulates on Phoenix's own model
    // (stepped by Catalyst's SwerveSubsystem). When it returns - see Numbers' constructor and
    // build.gradle - this is where it steps:
    // ROBOT.simSwerve.update();
  }

  // ------------------------------------------------------------------ driving

  @Teleop(name = "Drive", group = "Numbers",
          description = "581's two-pad bindings; held still on placeholder constants")
  public static class Drive extends CatalystOpMode {
    @Override
    protected void onStart() {
      ROBOT.startTeleop();
    }

    @Override
    protected void onEnd() {
      ROBOT.endTeleop();
    }
  }

  // ------------------------------------------------------------------ autos

  @Autonomous(name = "Selected on dashboard", group = "Numbers",
              description = "Runs whatever the dashboard auto chooser points at")
  public static class Dashboard extends CommandOpMode {
    public Dashboard() {
      super(() -> ROBOT.autonomous("Selected on dashboard", true, ROBOT.autos::selected));
    }
  }

  @Autonomous(name = "Do nothing", group = "Numbers",
              description = "Homes the hood and deploy; the drivetrain stays put")
  public static class DoNothing extends CommandOpMode {
    public DoNothing() {
      super(() -> ROBOT.autonomous("Do nothing", false, ROBOT.autos::doNothing));
    }
  }

  @Autonomous(name = "Center back-and-shoot", group = "Numbers",
              description = "Center start: retreat up to 77 inches, then aimed preload")
  public static class CenterBackAndShoot extends CommandOpMode {
    public CenterBackAndShoot() {
      super(() -> ROBOT.autonomous("Center back-and-shoot", true,
          ROBOT.autos::centerBackAndShoot));
    }
  }

  // 581's four routines (Left/Right normal, Left/Right special) are not offered. Their splines were
  // ported as single straight legs and never run: each leaves its start inside the trench on a
  // diagonal, into the trench's inner wall within the first second (worked out 2026-10-08). The
  // step lists stay in AutoRoutines for whoever gives them real paths.

  @Autonomous(name = "Left deep 2-sweep", group = "Numbers",
              description = "Depot side, at the centre line: trench out, bump in")
  public static class LeftDeepSweep extends CommandOpMode {
    public LeftDeepSweep() {
      super(() -> ROBOT.autonomous("Left deep 2-sweep", true,
          () -> ROBOT.autos.routine(AutoRoutines.Routine.LEFT_DEEP)));
    }
  }

  @Autonomous(name = "Right deep 2-sweep", group = "Numbers",
              description = "Outpost side, at the centre line: trench out, bump in")
  public static class RightDeepSweep extends CommandOpMode {
    public RightDeepSweep() {
      super(() -> ROBOT.autonomous("Right deep 2-sweep", true,
          () -> ROBOT.autos.routine(AutoRoutines.Routine.RIGHT_DEEP)));
    }
  }

  @Autonomous(name = "Left deep 1-pass", group = "Numbers",
              description = "Depot side: one deep collect, bump return, longer volley")
  public static class LeftDeepOnePass extends CommandOpMode {
    public LeftDeepOnePass() {
      super(() -> ROBOT.autonomous("Left deep 1-pass", true,
          () -> ROBOT.autos.routine(AutoRoutines.Routine.LEFT_DEEP_ONE_PASS)));
    }
  }

  @Autonomous(name = "Right deep 1-pass", group = "Numbers",
              description = "Outpost side: one deep collect, bump return, longer volley")
  public static class RightDeepOnePass extends CommandOpMode {
    public RightDeepOnePass() {
      super(() -> ROBOT.autonomous("Right deep 1-pass", true,
          () -> ROBOT.autos.routine(AutoRoutines.Routine.RIGHT_DEEP_ONE_PASS)));
    }
  }

  @Autonomous(name = "Left trench preload 1-pass", group = "Numbers",
              description = "Depot trench: preload, deep pass, central volley, end centre")
  public static class LeftTrenchPreload extends CommandOpMode {
    public LeftTrenchPreload() {
      super(() -> ROBOT.autonomous("Left trench preload 1-pass", true,
          () -> ROBOT.autos.routine(AutoRoutines.Routine.LEFT_TRENCH_PRELOAD)));
    }
  }

  @Autonomous(name = "Right trench preload 1-pass", group = "Numbers",
              description = "Outpost trench: preload, deep pass, central volley, end centre")
  public static class RightTrenchPreload extends CommandOpMode {
    public RightTrenchPreload() {
      super(() -> ROBOT.autonomous("Right trench preload 1-pass", true,
          () -> ROBOT.autos.routine(AutoRoutines.Routine.RIGHT_TRENCH_PRELOAD)));
    }
  }

  @Autonomous(name = "Right bump start 1-pass", group = "Numbers",
              description = "Outpost bump start: trench, deep pass, volley, end centre")
  public static class RightBumpStart extends CommandOpMode {
    public RightBumpStart() {
      super(() -> ROBOT.autonomous("Right bump start 1-pass", true,
          () -> ROBOT.autos.routine(AutoRoutines.Routine.RIGHT_BUMP_START)));
    }
  }

  @Autonomous(name = "Left Dolphin buddy 2-sweep", group = "Numbers",
              description = "Deep 2-sweep, first spot left 0.6 s sooner (Robodolphins)")
  public static class LeftDolphin extends CommandOpMode {
    public LeftDolphin() {
      super(() -> ROBOT.autonomous("Left Dolphin buddy 2-sweep", true,
          () -> ROBOT.autos.routine(AutoRoutines.Routine.LEFT_DOLPHIN)));
    }
  }

  @Autonomous(name = "Right Dolphin buddy 2-sweep", group = "Numbers",
              description = "Deep 2-sweep, first spot left 0.6 s sooner (Robodolphins)")
  public static class RightDolphin extends CommandOpMode {
    public RightDolphin() {
      super(() -> ROBOT.autonomous("Right Dolphin buddy 2-sweep", true,
          () -> ROBOT.autos.routine(AutoRoutines.Routine.RIGHT_DOLPHIN)));
    }
  }

  @Autonomous(name = "Left trench dip 1-pass", group = "Numbers",
              description = "Trench start, wait 4.25 s, short dip, trench back, preset volley")
  public static class LeftTrenchDip extends CommandOpMode {
    public LeftTrenchDip() {
      super(() -> ROBOT.autonomous("Left trench dip 1-pass", true,
          () -> ROBOT.autos.routine(AutoRoutines.Routine.LEFT_WIDE_DASH)));
    }
  }

  @Autonomous(name = "Right trench dip 1-pass", group = "Numbers",
              description = "Trench start, wait 4.25 s, short dip, trench back, preset volley")
  public static class RightTrenchDip extends CommandOpMode {
    public RightTrenchDip() {
      super(() -> ROBOT.autonomous("Right trench dip 1-pass", true,
          () -> ROBOT.autos.routine(AutoRoutines.Routine.RIGHT_WIDE_DASH)));
    }
  }

  @Autonomous(name = "Left trench disruptor", group = "Numbers",
              description = "Depot trench start: tucked bumper curve toward midfield")
  public static class LeftTrenchDisruptor extends CommandOpMode {
    public LeftTrenchDisruptor() {
      super(() -> ROBOT.autonomous("Left trench disruptor", true,
          () -> ROBOT.autos.routine(AutoRoutines.Routine.LEFT_DISRUPTOR)));
    }
  }

  @Autonomous(name = "Right trench disruptor", group = "Numbers",
              description = "Outpost trench start: tucked bumper curve toward midfield")
  public static class RightTrenchDisruptor extends CommandOpMode {
    public RightTrenchDisruptor() {
      super(() -> ROBOT.autonomous("Right trench disruptor", true,
          () -> ROBOT.autos.routine(AutoRoutines.Routine.RIGHT_DISRUPTOR)));
    }
  }

  // ------------------------------------------------------------------ bring-up (docs/BRING_UP.md)

  /**
   * A bring-up mode: its command, with the managers paused and every mechanism neutral for as long
   * as the mode runs - not just the command - so nothing spins that the mode did not ask for.
   */
  abstract static class BringUp extends CommandOpMode {
    private final boolean pauseManagers;
    private final boolean holdDrivetrain;

    BringUp(Supplier<Command> command, boolean pauseManagers, boolean holdDrivetrain) {
      super(command);
      this.pauseManagers = pauseManagers;
      this.holdDrivetrain = holdDrivetrain;
    }

    @Override
    protected void onStart() {
      ROBOT.enterBringUp(pauseManagers, holdDrivetrain);
      super.onStart();
    }

    @Override
    protected void onEnd() {
      try {
        super.onEnd();
      } finally {
        ROBOT.exitBringUp();
      }
    }
  }

  @Utility(name = "System check", group = "Bring-up",
           description = "Read-only advisory device, battery and camera report")
  public static class SystemCheckMode extends CommandOpMode {
    public SystemCheckMode() {
      super(ROBOT::systemCheck);
    }
  }

  @Utility(name = "Find motor", group = "Bring-up",
           description = "1.5 V for 1 s on the id in Setup/FindMotorId; says what moved")
  public static class FindMotor extends BringUp {
    public FindMotor() {
      super(ROBOT::findMotor, true, true);
    }
  }

  @Utility(name = "Zero wheels here", group = "Bring-up",
           description = "Wheels straight, bevels left: every CANcoder reads zero, kept")
  public static class ZeroWheels extends BringUp {
    public ZeroWheels() {
      super(ROBOT::zeroWheelsHere, true, true);
    }
  }

  @Utility(name = "Wheel directions (on blocks)", group = "Bring-up",
           description = "Forward, left, then turning left: every wheel must agree")
  public static class WheelDirections extends BringUp {
    public WheelDirections() {
      super(() -> ROBOT.guarded("Wheel directions", DriveGuard.Use.CALIBRATE, ROBOT::wheelDirections),
          true, false);
    }
  }

  @Utility(name = "Wheel radius calibration", group = "Bring-up",
           description = "Three turns on carpet; prints the wheel radius odometry implies")
  public static class WheelRadius extends BringUp {
    public WheelRadius() {
      super(() -> ROBOT.guarded("Wheel radius calibration", DriveGuard.Use.CALIBRATE,
          ROBOT::wheelRadiusCalibration), true, false);
    }
  }

  @Utility(name = "Slip current", group = "Bring-up",
           description = "Bumper against a wall: ramps the drive until a wheel slips")
  public static class SlipCurrent extends BringUp {
    public SlipCurrent() {
      super(() -> ROBOT.guarded("Slip current", DriveGuard.Use.CALIBRATE, ROBOT::slipCurrentCalibration),
          true, false);
    }
  }

  @Utility(name = "Zero hood here", group = "Bring-up",
           description = "The hood is fully down now: put its zero here. Drives nothing")
  public static class HomeHood extends BringUp {
    public HomeHood() {
      super(ROBOT::homeHood, false, false);
    }
  }

  @Utility(name = "Zero intake here", group = "Bring-up",
           description = "Intake fully stowed now: zero here. It then extends - hands clear")
  public static class HomeDeploy extends BringUp {
    public HomeDeploy() {
      super(ROBOT::homeDeploy, false, false);
    }
  }

  // ==========================================================================================
  // Field Lab - the planned measurement campaign, for the afternoon we get a real field.
  //
  // A campaign banks each procedure as it finishes, so DISABLE PAUSES IT and enabling resumes from
  // the next unfinished procedure. That is the battery-swap workflow, not a workaround for it.
  // The current prompt is on /Catalyst/FieldLab/Prompt; answer it by changing
  // /Catalyst/Tuning/FieldLab/Value and then /Catalyst/Tuning/FieldLab/Advance from Console or the
  // tablet. Pull the .wpilog afterwards and run the library's tools/fieldlab.py over it.
  // ==========================================================================================

  /**
   * A Field Lab campaign, with the managers paused for its duration.
   *
   * <p>Pausing them is not optional, and leaving it out was a real bug: the managers write every
   * mechanism on every tick, so the shot map's hood and flywheel setpoints were overwritten the same
   * loop they were set and the sweep would have measured nothing. Worse quietly — 581's managers
   * warm-idle the shooter whenever the robot is enabled, so a campaign would have run its whole
   * session with the flywheel spinning at 750 RPM that nobody asked for.
   *
   * <p>The drivetrain is NOT held: a campaign drives. That is the one difference from the bring-up
   * modes, most of which want it still.
   *
   * <p>The shooter survives the pause because its setpoint is applied by a default command that
   * re-reads {@code targetRps} every loop from the scheduler, which an op mode runs, rather than from
   * the managers' loop. The hood survives it because {@code setAngleDeg} commands the Talon directly.
   * Both were checked; neither is an assumption.
   */
  abstract static class FieldLab extends FieldLabOpMode {
    FieldLab(TestCampaign campaign) {
      super(campaign);
    }

    private boolean started;

    @Override
    protected void onStart() {
      // A campaign drives, so it answers to the drive guard like every other mode that does.
      // CALIBRATE, not DRIVE: a campaign exists to measure the calibration values, so it must be
      // allowed to run while those are still placeholders — but NOT while the CAN wiring or the wheel
      // zeros are unconfirmed, because then "the drive motor" may be a steer motor and the offsets are
      // wrong. That is exactly the distinction DriveGuard.Use.CALIBRATE draws.
      //
      // Without this the campaign scheduled itself and drove regardless, which is the one thing the
      // guard exists to prevent and the reason it is checked before the managers are touched.
      DriveGuard.Verdict v = ROBOT.guard(DriveGuard.Use.CALIBRATE);
      if (!v.allowed()) {
        String text = "[Numbers] Field Lab refused. " + v.message();
        DriverStationErrors.reportError(text, false);
        System.out.println(text);
        CatalystLog.log("FieldLab/Refused", v.message());
        return;
      }
      started = true;
      ROBOT.enterBringUp(true, false);
      super.onStart();
    }

    @Override
    protected void onEnd() {
      // Only give back what was taken. A refused campaign never paused the managers, and calling
      // exitBringUp() anyway would un-pause managers that something else may have paused.
      if (!started) {
        return;
      }
      started = false;
      // finally, as the bring-up modes do: a campaign that threw on its way out must still give the
      // managers back, or the robot is left with every mechanism neutral and no way to drive it.
      try {
        super.onEnd();
      } finally {
        ROBOT.exitBringUp();
      }
    }
  }

  @Utility(name = "Field day (full)", group = "Field Lab",
           description = "Wheel radius, slip current, feedforward, drift, shot map, aim, soak. ~90 min, resumable")
  public static class FieldDay extends FieldLab {
    public FieldDay() {
      super(NumbersCampaigns.fieldDay(ROBOT));
    }
  }

  @Utility(name = "Field day (drivetrain only)", group = "Field Lab",
           description = "The three calibrations and odometry drift. ~25 min - run this if field time is short")
  public static class FieldDayDrivetrain extends FieldLab {
    public FieldDayDrivetrain() {
      super(NumbersCampaigns.drivetrainOnly(ROBOT));
    }
  }

  @Utility(name = "SysId drive: quasistatic forward", group = "SysId")
  public static class SysIdQuasistaticForward extends BringUp {
    public SysIdQuasistaticForward() {
      super(() -> ROBOT.guarded("SysId", DriveGuard.Use.CALIBRATE,
          () -> ROBOT.driveSysId.quasistatic(SysIdRoutine.Direction.FORWARD)), true, false);
    }
  }

  @Utility(name = "SysId drive: quasistatic reverse", group = "SysId")
  public static class SysIdQuasistaticReverse extends BringUp {
    public SysIdQuasistaticReverse() {
      super(() -> ROBOT.guarded("SysId", DriveGuard.Use.CALIBRATE,
          () -> ROBOT.driveSysId.quasistatic(SysIdRoutine.Direction.REVERSE)), true, false);
    }
  }

  @Utility(name = "SysId drive: dynamic forward", group = "SysId")
  public static class SysIdDynamicForward extends BringUp {
    public SysIdDynamicForward() {
      super(() -> ROBOT.guarded("SysId", DriveGuard.Use.CALIBRATE,
          () -> ROBOT.driveSysId.dynamic(SysIdRoutine.Direction.FORWARD)), true, false);
    }
  }

  @Utility(name = "SysId drive: dynamic reverse", group = "SysId")
  public static class SysIdDynamicReverse extends BringUp {
    public SysIdDynamicReverse() {
      super(() -> ROBOT.guarded("SysId", DriveGuard.Use.CALIBRATE,
          () -> ROBOT.driveSysId.dynamic(SysIdRoutine.Direction.REVERSE)), true, false);
    }
  }
}
