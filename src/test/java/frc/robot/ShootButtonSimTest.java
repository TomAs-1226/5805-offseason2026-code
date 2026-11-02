package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.hardware.CANrange;
import frc.robot.aiming.NumbersAiming;
import frc.robot.managers.RobotManagerState;
import java.util.EnumSet;
import java.util.Set;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.GamepadSim;

/**
 * The driver's own map (2026-10-04), through the buttons themselves: the whole robot in simulation,
 * the Drive mode's bindings, and one simulated pad - there is no operator. The robot shoots only
 * while RT is down (one press must not leave it shooting), targets only our hub, and the
 * force shot (D-pad right) and the unjam (B) last as long as their buttons too. Shoot never turns
 * into a shuttle by itself, nor a shuttle into a shot: the driver chose the two buttons.
 *
 * <p>{@code ShootOnlyWhileHeldSimTest} checks the hold rule in RobotManager; this one checks that
 * {@link Numbers#bindControls} reports both edges of each button to it, on the buttons the driver
 * asked for.
 */
class ShootButtonSimTest {
  private static final Set<RobotManagerState> SCORING =
      EnumSet.of(RobotManagerState.PREPARE_SCORE, RobotManagerState.SCORE);
  private static final Set<RobotManagerState> SHUTTLING =
      EnumSet.of(RobotManagerState.PREPARE_FEED, RobotManagerState.FEED);
  private static final Set<RobotManagerState> FORCE =
      EnumSet.of(RobotManagerState.PREPARE_FORCE_SCORE, RobotManagerState.FORCE_SCORE);
  private static final Set<RobotManagerState> IDLE = EnumSet.of(RobotManagerState.IDLE);

  /** Runs {@code loops} loops and checks, after each, that RobotManager is in one of {@code allowed}. */
  private static void runIn(Numbers robot, Set<RobotManagerState> allowed, int loops, String what)
      throws InterruptedException {
    for (int i = 0; i < loops; i++) {
      robot.periodic();
      Thread.sleep(20);
      RobotManagerState state = robot.robotManager.getState();
      assertTrue(allowed.contains(state), what + ": " + state + " at loop " + i);
    }
  }

  /** A few loops for a button's edge to reach the robot, with no claim about the state meanwhile. */
  private static void settle(Numbers robot) throws InterruptedException {
    for (int i = 0; i < 3; i++) {
      robot.periodic();
      Thread.sleep(20);
    }
  }

  private static String nt(String key) {
    return NetworkTableInstance.getDefault().getEntry("/Catalyst/" + key).getString("");
  }

  private static boolean flag(String key) {
    return NetworkTableInstance.getDefault().getEntry("/Catalyst/" + key).getBoolean(false);
  }

  /**
   * An Xbox-style pad as the 2027 Driver Station's gamepad layout reports it: six axes - the sticks,
   * then the two triggers at rest on 0 - and the gamepad's buttons.
   */
  private static GamepadSim pad(int port) {
    GamepadSim pad = new GamepadSim(port);
    pad.setAxesMaximumIndex(5);
    pad.setAxesAvailable(0b111111);
    pad.setButtonsMaximumIndex(25);
    pad.setButtonsAvailable((1L << 26) - 1);
    for (int axis = 0; axis < 6; axis++) {
      pad.setRawAxis(axis, 0.0);
    }
    pad.notifyNewData();
    return pad;
  }

  private static void pull(GamepadSim pad, boolean right, double amount) {
    if (right) {
      pad.setRightTriggerAxis(amount);
    } else {
      pad.setLeftTriggerAxis(amount);
    }
    pad.notifyNewData();
  }

  @Test
  void theRobotShootsAndShuttlesOnlyWhileTheirButtonsAreDown() throws Exception {
    assert HAL.initialize();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
    GamepadSim driver = pad(Constants.Controllers.DRIVER);
    Thread.sleep(100);

    Numbers robot = new Numbers();
    // Model a healthy loaded hopper explicitly. A zero/absent CANrange is not "full".
    // This handle addresses the same simulated device Numbers reads, without a second CAN claim.
    CANrange range = new CANrange(Constants.Mechanisms.HOPPER_CANRANGE,
        Constants.phoenixBus(Constants.SENSOR_BUS));
    range.getSimState().setSupplyVoltage(12.0);
    range.getSimState().setDistance(0.05);
    // Blue, in the blue alliance zone 2.5 m west of the hub: the shoot button scores here.
    Pose2d inZone = new Pose2d(NumbersAiming.BLUE_HUB[0] - 2.5, NumbersAiming.BLUE_HUB[1],
        Rotation2d.fromDegrees(180));
    // The neutral zone, 3 m the other side of the hub: nothing scores from here.
    Pose2d outOfZone = new Pose2d(NumbersAiming.BLUE_HUB[0] + 3.0, NumbersAiming.BLUE_HUB[1],
        Rotation2d.fromDegrees(180));
    robot.drive.resetPose(inZone);
    robot.startTeleop();
    for (int i = 0; i < 10; i++) {
      robot.periodic();
      Thread.sleep(20);
    }
    // ---- The warm-up. The simulated hopper reads full, and the robot is in our zone facing the hub:
    // 581's robot would spin up, aim and cap the speed by itself. Numbers does that only at assist
    // level FULL (the drive team, 2026-10-05). Below it the robot waits for RT, and only the cameras
    // get ready.
    assertEquals(frc.robot.drive.AssistLevel.LIGHT, robot.assistLevel());
    runIn(robot, IDLE, 20, "a full hopper in our zone at LIGHT, nothing pressed");
    assertTrue(flag("Numbers/Shot/LikelySoon"), "the cameras are told a shot is likely");
    assertFalse(robot.aiming.shotAim().active(), "and the aim has not taken the heading or the speed");
    robot.stepAssistLevel(true);
    assertEquals(frc.robot.drive.AssistLevel.FULL, robot.assistLevel());
    settle(robot);
    runIn(robot, EnumSet.of(RobotManagerState.WARMUP_SCORE), 20, "the same at FULL: it warms up");
    assertTrue(robot.aiming.shotAim().active(), "and aims");
    robot.stepAssistLevel(false);
    settle(robot);
    runIn(robot, IDLE, 20, "back at LIGHT: it lets go");
    assertFalse(robot.aiming.shotAim().active());

    // The rest is not about the warm-up: stop reading the hopper's range sensor, as the pit's Driver
    // Station option does.
    NetworkTableInstance.getDefault().getTable("DSOptions").getEntry("UseCANRange").setBoolean(false);
    settle(robot);
    runIn(robot, IDLE, 10, "nothing pressed");
    assertFalse(flag("Numbers/Shot/LikelySoon"), "no full hopper, no shot likely");
    assertTrue(flag("Numbers/Driver/TriggersSeen"), "this pad sends its triggers, and the robot says so");

    // ---- RT down: a shot, for as long as it is down.
    pull(driver, true, 1.0);
    settle(robot);
    runIn(robot, SCORING, 60, "RT held");

    // ---- RT up: over, and it stays over. This is what one press used to get wrong.
    pull(driver, true, 0.0);
    settle(robot);
    runIn(robot, IDLE, 100, "RT let go");

    // ---- A tap is a tap, and a trigger only brushed is not a press at all.
    pull(driver, true, 1.0);
    settle(robot);
    assertTrue(SCORING.contains(robot.robotManager.getState()), "tapped: " + robot.robotManager.getState());
    pull(driver, true, 0.0);
    settle(robot);
    runIn(robot, IDLE, 50, "after a tap");
    pull(driver, true, 0.15);
    settle(robot);
    runIn(robot, IDLE, 20, "RT brushed, under the threshold");
    pull(driver, true, 0.0);
    settle(robot);

    // ---- RT never becomes shuttle outside our zone; it keeps a hub prespin and waits to return.
    robot.drive.resetPose(outOfZone);
    settle(robot);
    pull(driver, true, 1.0);
    settle(robot);
    runIn(robot, EnumSet.of(RobotManagerState.PREPARE_SCORE), 40, "RT outside our zone stays hub-only");
    assertEquals("OUT OF ZONE", robot.robotManager.blockedBy());
    pull(driver, true, 0.0);
    settle(robot);
    runIn(robot, IDLE, 20, "RT let go outside our zone");
    robot.drive.resetPose(inZone);
    settle(robot);

    // Y is an explicit shuttle even inside our alliance zone; releasing it always stops.
    driver.setFaceUpButton(true);
    driver.notifyNewData();
    settle(robot);
    runIn(robot, SHUTTLING, 10, "Y held inside our zone");
    pull(driver, true, 1.0);
    settle(robot);
    runIn(robot, SHUTTLING, 5, "Y keeps shuttle ownership with RT held too");
    driver.setFaceUpButton(false);
    driver.notifyNewData();
    settle(robot);
    runIn(robot, SCORING, 5, "Y release restores the still-held hub-only RT");
    pull(driver, true, 0.0);
    settle(robot);
    runIn(robot, IDLE, 10, "both released inside our zone");

    // ---- The force shot, D-pad right (the pad's small right bumper).
    driver.setDpadRightButton(true);
    driver.notifyNewData();
    settle(robot);
    runIn(robot, FORCE, 40, "D-pad right held");
    driver.setDpadRightButton(false);
    driver.notifyNewData();
    settle(robot);
    runIn(robot, IDLE, 50, "D-pad right let go");

    // ---- The unjam, B (the back-right paddle): a tap. It runs about a second with the button up,
    // and stops by itself.
    double tapped = org.wpilib.system.Timer.getTimestamp();
    driver.setFaceRightButton(true);
    driver.notifyNewData();
    settle(robot);
    driver.setFaceRightButton(false);
    driver.notifyNewData();
    runIn(robot, EnumSet.of(RobotManagerState.UNJAM), 3, "B tapped and let go");
    while (robot.robotManager.getState() == RobotManagerState.UNJAM) {
      assertTrue(org.wpilib.system.Timer.getTimestamp() - tapped < 3.0, "a tap is still unjamming");
      robot.periodic();
      Thread.sleep(20);
    }
    double ran = org.wpilib.system.Timer.getTimestamp() - tapped;
    System.out.printf("[buttons] one tap of B unjammed for %.2f s%n", ran);
    assertTrue(ran > 0.8 && ran < 1.6, "about a second: " + ran);
    runIn(robot, IDLE, 30, "after the tap");

    // ---- The intake: LT, and LB (intake and face). It runs while either is down, starts pulled in,
    // stays out once it has been asked for, and comes back in on D-pad up.
    assertTrue(flag("HopperManager/OperatorWantsStow"), "it starts pulled in");
    pull(driver, false, 1.0);
    settle(robot);
    assertTrue(flag("HopperManager/DriverWantsIntake"), "LT runs the intake");
    // RB with an intake button down gives the intake the current, and is not overdrive.
    driver.setRightBumperButton(true);
    driver.notifyNewData();
    settle(robot);
    assertTrue(robot.power.prioritizeIntake(), "RB with LT: the intake has the current");
    driver.setRightBumperButton(false);
    driver.notifyNewData();
    settle(robot);
    assertFalse(robot.power.prioritizeIntake(), "and the current goes back");
    pull(driver, false, 0.0);
    settle(robot);
    assertFalse(flag("HopperManager/DriverWantsIntake"), "LT let go");
    assertFalse(flag("HopperManager/OperatorWantsStow"), "and the intake stays out");
    driver.setLeftBumperButton(true);
    driver.notifyNewData();
    settle(robot);
    assertTrue(flag("HopperManager/DriverWantsIntake"), "LB runs the intake");
    assertTrue(flag("Numbers/Shared/FaceTravel"), "and faces the left stick");
    driver.setLeftBumperButton(false);
    driver.notifyNewData();
    settle(robot);
    assertFalse(flag("HopperManager/DriverWantsIntake"), "both up: the intake stops");
    driver.setDpadUpButton(true);
    driver.notifyNewData();
    settle(robot);
    driver.setDpadUpButton(false);
    driver.notifyNewData();
    settle(robot);
    assertTrue(flag("HopperManager/OperatorWantsStow"), "D-pad up pulls it in");
    // Measure the actual input path: both translation components and manual rotation scale once.
    driver.setRawAxis(0, -.01);
    driver.setRawAxis(1, -.8);
    driver.setRawAxis(2, .4);
    driver.notifyNewData();
    settle(robot);
    var velocityField = Numbers.class.getDeclaredField("rawVelocity");
    velocityField.setAccessible(true);
    var omegaField = Numbers.class.getDeclaredField("rawOmega");
    omegaField.setAccessible(true);
    double[] normal = ((double[]) velocityField.get(robot)).clone();
    double normalOmega = omegaField.getDouble(robot);
    assertTrue(Math.hypot(normal[0], normal[1]) > .1);
    assertTrue(Math.abs(normal[1]) > 0, "small diagonal component survives the normal profile");
    assertEquals(.01 / .8, normal[1] / normal[0], 1e-9);
    assertTrue(Math.abs(normalOmega) > .1);
    // RB alone is held boosted collection; it never requests drive overdrive.
    driver.setRightBumperButton(true);
    driver.notifyNewData();
    settle(robot);
    double[] boosted = (double[]) velocityField.get(robot);
    assertEquals(normal[0] * .70, boosted[0], 1e-9);
    assertEquals(normal[1] * .70, boosted[1], 1e-9);
    assertEquals(normalOmega * .70, omegaField.getDouble(robot), 1e-9);
    assertTrue(robot.power.prioritizeIntake(), "RB alone gives intake current");
    assertTrue(flag("HopperManager/DriverWantsIntake"), "RB alone collects");
    assertFalse(flag("Drive/Overdrive"), "RB does not engage drivetrain turbo");
    assertEquals(.70, NetworkTableInstance.getDefault()
        .getEntry("/Catalyst/Numbers/Driver/ModeSpeedScale").getDouble(0), 1e-9);
    driver.setRightBumperButton(false);
    driver.notifyNewData();
    settle(robot);

    double[] restored = (double[]) velocityField.get(robot);
    assertEquals(normal[0], restored[0], 1e-9);
    assertEquals(normal[1], restored[1], 1e-9);
    assertEquals(normalOmega, omegaField.getDouble(robot), 1e-9);
    driver.setRawAxis(0, 0); driver.setRawAxis(1, 0); driver.setRawAxis(2, 0);
    driver.notifyNewData(); settle(robot);
    assertFalse(flag("HopperManager/DriverWantsIntake"), "releasing RB alone stops collection");
    assertFalse(robot.power.prioritizeIntake());
    assertEquals(1.0, NetworkTableInstance.getDefault()
        .getEntry("/Catalyst/Numbers/Driver/ModeSpeedScale").getDouble(0), 1e-9);

    // ---- Defend mode, A: the intake in, and the shot and the intake deaf until A again.
    pull(driver, false, 1.0);
    settle(robot);
    pull(driver, false, 0.0);
    settle(robot);
    driver.setFaceDownButton(true);
    driver.notifyNewData();
    settle(robot);
    driver.setFaceDownButton(false);
    driver.notifyNewData();
    settle(robot);
    assertTrue(flag("Numbers/DefendMode"), "A turns defend mode on");
    assertEquals(0, NetworkTableInstance.getDefault()
        .getEntry("/Catalyst/RobotManager/CommandedRpm").getDouble(-1), 0);
    assertTrue(flag("Drive/Overdrive"), "A uses brownout-protected drivetrain power");
    assertTrue(flag("HopperManager/OperatorWantsStow"), "and the intake comes in");
    pull(driver, true, 1.0);
    pull(driver, false, 1.0);
    settle(robot);
    runIn(robot, IDLE, 20, "RT held in defend mode");
    assertFalse(flag("HopperManager/DriverWantsIntake"), "LT does nothing in defend mode");
    pull(driver, true, 0.0);
    pull(driver, false, 0.0);
    settle(robot);
    driver.setFaceDownButton(true);
    driver.notifyNewData();
    settle(robot);
    driver.setFaceDownButton(false);
    driver.notifyNewData();
    settle(robot);
    assertFalse(flag("Numbers/DefendMode"), "A again turns it off");

    // ---- The mode ends with RT down: the shot ends with it, and nothing is left pressed.
    pull(driver, true, 1.0);
    settle(robot);
    runIn(robot, SCORING, 5, "RT held as the mode ends");
    robot.endTeleop();
    assertEquals(RobotManagerState.IDLE, robot.robotManager.getState(), "the Drive mode ended");
    runIn(robot, IDLE, 20, "after the Drive mode");

    pull(driver, true, 0.0);
    Scheduler.getDefault().cancelAll();
    HAL.shutdown();
  }
}
