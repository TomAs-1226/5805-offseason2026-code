package frc.robot;

import frc.lib.catalyst.command.Commands;
import frc.lib.catalyst.logging.CatalystLog;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.TimedRobot;
import org.wpilib.system.DataLogManager;

/** Explicit NI lifecycle profile; the native 2027 annotated OpModeRobot remains separate. */
public final class NiDriverStationRobot extends TimedRobot {
  private final Numbers robot = new Numbers();
  private Command autonomous;
  private Command teleop;
  private String runningAutoName = "";
  private boolean utilityHeld;

  public NiDriverStationRobot() {
    DataLogManager.start();
    DriverStation.startDataLog(DataLogManager.getLog());
    AdvisoryPreflight.run();
  }

  private boolean enabledForThisProfile() {
    return DriverStationCompatibility.isNi() && RobotState.isDSAttached()
        && RobotState.isEnabled() && !RobotState.isEStopped();
  }

  @Override
  public void robotPeriodic() {
    // RobotState's enabled check also requires a DS connection. Do not leave commands
    // owned by a disconnected station waiting for an eventual framework phase transition.
    if (!enabledForThisProfile() && (autonomous != null || teleop != null)) stopOwned();
    // Numbers owns the one scheduler tick in this explicit profile. Never tick it here too.
    robot.periodic();
    CatalystLog.log("Numbers/DriverStation/Lifecycle", "NI TimedRobot");
    CatalystLog.log("Numbers/DriverStation/ProfileEnabled", DriverStationCompatibility.isNi());
    CatalystLog.log("Numbers/DriverStation/Mode", RobotState.getRobotMode().name());
    CatalystLog.log("Numbers/DriverStation/SelectedAuto", robot.autos.selector().getSelectedName());
    CatalystLog.log("Numbers/DriverStation/RunningAuto", autonomous != null
        && Scheduler.getDefault().isScheduledOrRunning(autonomous) ? runningAutoName : "");
    CatalystLog.log("Numbers/DriverStation/TeleopRunning", teleop != null
        && Scheduler.getDefault().isScheduledOrRunning(teleop));
  }

  @Override
  public void autonomousInit() {
    stopOwned();
    if (!enabledForThisProfile()) return;
    runningAutoName = robot.autos.selector().getSelectedName();
    autonomous = robot.autonomous(NumbersAutos.CHOOSER_OP_MODE, true, robot.autos::selected);
    Scheduler.getDefault().schedule(autonomous);
  }

  @Override
  public void autonomousExit() {
    stopOwned();
  }

  @Override
  public void teleopInit() {
    stopOwned();
    if (!enabledForThisProfile()) return;
    boolean[] started = {false};
    teleop = Commands.run(() -> {
      if (!started[0]) {
        started[0] = true;
        // Bind within this long-lived command, so command3 gives the triggers ForCommand
        // scope even though NI has no selected opmode ID. A runOnce child would expire
        // immediately; binding directly in teleopInit would instead make global triggers.
        robot.startTeleop();
      }
    }).finallyDo(() -> {
      if (started[0]) robot.endTeleop();
    }).withName("NI teleop lifecycle");
    Scheduler.getDefault().schedule(teleop);
  }

  @Override
  public void teleopExit() {
    stopOwned();
  }

  @Override
  public void disabledInit() {
    stopOwned();
  }

  @Override
  public void utilityInit() {
    stopOwned();
    // NI Test/Utility never selects an implicit calibration or moves a mechanism.
    utilityHeld = true;
    robot.enterBringUp(true, true);
  }

  @Override
  public void utilityExit() {
    releaseUtility();
  }

  private void stopOwned() {
    Command previousAuto = autonomous;
    Command previousTeleop = teleop;
    autonomous = teleop = null;
    runningAutoName = "";
    try {
      if (previousAuto != null) Scheduler.getDefault().cancel(previousAuto);
    } finally {
      try {
        if (previousTeleop != null) Scheduler.getDefault().cancel(previousTeleop);
      } finally {
        robot.robotManager.stopIntake();
        robot.robotManager.stopEject();
        robot.robotManager.idleRequest();
      }
    }
  }

  private void releaseUtility() {
    if (!utilityHeld) return;
    utilityHeld = false;
    robot.exitBringUp();
  }

  @Override
  public void close() {
    try {
      stopOwned();
    } finally {
      try {
        releaseUtility();
      } finally {
        super.close();
      }
    }
  }
}
