package frc.robot;

import frc.lib.catalyst.logging.CatalystLog;
import frc.lib.catalyst.util.AlertManager;
import frc.robot.deploy.Deploy;
import frc.robot.hood.Hood;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;
import org.wpilib.networktables.BooleanEntry;
import org.wpilib.networktables.NetworkTableInstance;

/**
 * Measuring the intake's and the hood's travel by hand, once: the pit's half of what keeps either
 * from being driven through an end ({@link frc.robot.lib.mechanisms.TravelGuard}).
 *
 * <p>With the robot <b>disabled</b>, the intake stowed and the hood down, set {@code
 * /Catalyst/Numbers/Setup/MeasureTravel} true (Console: Tunables, Bring-up). Both mechanisms let go
 * and coast. Slide the intake fully out and back, and move the hood fully up and back - as often as
 * you like; only the two extremes count. Set it false. Each travel that looks like a full one is
 * saved beside the robot's other measurements and used at once, and each mechanism's zero is put
 * exactly where it was left. A mechanism that was not moved keeps what it had.
 *
 * <p>Starting stowed and down is what lets it check the motors' directions: a count that falls as the
 * intake comes out belongs to a motor that would extend it by driving inward, and that travel is
 * refused with the reason. So is one where the intake's two sides did not count alike.
 *
 * <p>No motor is driven at any point: it only runs disabled, and enabling the robot ends it. Redo it
 * whenever a rack, a stop or a hood part is changed.
 */
final class TravelSetup {
  static final String DEPLOY_KEY = "Mechanisms.DEPLOY_TRAVEL_MOTOR_ROTATIONS";
  static final String HOOD_KEY = "Mechanisms.HOOD_TRAVEL_DEG";

  private final Deploy deploy;
  private final Hood hood;
  private final BooleanEntry request = NetworkTableInstance.getDefault()
      .getBooleanTopic(NumbersTunables.MEASURE_TRAVEL).getEntry(false);
  private boolean measuring;
  private String status = "not measuring";

  TravelSetup(Deploy deploy, Hood hood) {
    this.deploy = deploy;
    this.hood = hood;
    request.set(false);
  }

  boolean measuring() {
    return measuring;
  }

  /** Once a loop, enabled or not. */
  void periodic() {
    // Not on a field: measuring lets the intake and the hood go loose and forgets their zeros.
    boolean wanted = request.get(false) && !(RobotState.isFMSAttached() && !measuring);
    boolean enabled = RobotState.isEnabled();
    if (!measuring && wanted) {
      if (enabled) {
        request.set(false);
        say("travel is measured with the robot DISABLED: disable it, then set MeasureTravel again");
      } else {
        // Begun stowed and down - which is how the robot is switched on - the way each count then
        // runs says whether its motor is the right way round, without the motor being driven.
        deploy.beginHandTravel(true);
        hood.beginHandTravel(true);
        measuring = true;
        say("MEASURING: the intake and the hood are loose. START with the intake stowed and the hood "
            + "down. Slide the intake fully out and back in, move the hood fully up and back down, then "
            + "set MeasureTravel false");
      }
    } else if (measuring && (!wanted || enabled)) {
      finish(enabled);
    }
    CatalystLog.log("Numbers/Setup/Travel/Measuring", measuring);
    CatalystLog.log("Numbers/Setup/Travel/Status", status);
  }

  private void finish(boolean becauseEnabled) {
    measuring = false;
    request.set(false);
    Deploy.HandResult intake = deploy.endHandTravel();
    Hood.HandResult hoodResult = hood.endHandTravel();
    // Only on the robot: in simulation there is nothing to remember, and the file is the project's.
    if (intake.ok() && RobotBase.isReal()) {
      Constants.measured(DEPLOY_KEY, intake.travelMotorRotations());
    }
    if (hoodResult.ok() && RobotBase.isReal()) {
      Constants.measured(HOOD_KEY, hoodResult.travelDeg());
    }
    CatalystLog.log("Numbers/Setup/Travel/Intake", intake.message());
    CatalystLog.log("Numbers/Setup/Travel/Hood", hoodResult.message());
    say((becauseEnabled ? "ended because the robot was enabled. " : "")
        + "Intake: " + intake.message() + " Hood: " + hoodResult.message());
  }

  private void say(String text) {
    status = text;
    System.out.println("[Numbers] Measure travel: " + text);
    AlertManager.getInstance().info("Numbers", "Measure travel: " + text);
  }
}
