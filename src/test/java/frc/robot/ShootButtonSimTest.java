package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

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
 * The drive team's rule (2026-10-04), through the buttons themselves: the whole robot in simulation,
 * the Drive mode's bindings, and two simulated pads. The robot shoots only while the driver's L1 is
 * down - one press must not leave it shooting - and the operator's force shot (R1) and unjam
 * (Triangle) last as long as their buttons too. Cross stops a shot with L1 still down.
 *
 * <p>{@code ShootOnlyWhileHeldSimTest} checks the rule in RobotManager; this one checks that
 * {@link Numbers#bindControls} reports both edges of each button to it.
 */
class ShootButtonSimTest {
  private static final Set<RobotManagerState> SCORING =
      EnumSet.of(RobotManagerState.PREPARE_SCORE, RobotManagerState.SCORE);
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

  /** A DualSense as the 2027 Driver Station reports it: four axes at rest and the gamepad's buttons. */
  private static GamepadSim pad(int port) {
    GamepadSim pad = new GamepadSim(port);
    pad.setAxesMaximumIndex(3);
    pad.setAxesAvailable(0b1111);
    pad.setButtonsMaximumIndex(25);
    pad.setButtonsAvailable((1L << 26) - 1);
    for (int axis = 0; axis < 4; axis++) {
      pad.setRawAxis(axis, 0.0);
    }
    pad.notifyNewData();
    return pad;
  }

  @Test
  void theRobotShootsOnlyWhileTheButtonIsDown() throws Exception {
    assert HAL.initialize(500, 0);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
    GamepadSim driver = pad(Constants.Controllers.DRIVER);
    GamepadSim operator = pad(Constants.Controllers.OPERATOR);
    Thread.sleep(100);

    Numbers robot = new Numbers();
    // Blue, in the blue alliance zone 2.5 m west of the hub: the shoot button scores here.
    robot.drive.resetPose(new Pose2d(NumbersAiming.BLUE_HUB[0] - 2.5, NumbersAiming.BLUE_HUB[1],
        Rotation2d.fromDegrees(180)));
    robot.startTeleop();
    for (int i = 0; i < 10; i++) {
      robot.periodic();
      Thread.sleep(20);
    }
    // The simulated hopper reads full, and a full hopper in our zone warms up on its own (which this
    // test is not about): stop reading its range sensor, as the pit's Driver Station option does.
    // After the first loops, which write every option back to its default.
    NetworkTableInstance.getDefault().getTable("DSOptions").getEntry("UseCANRange").setBoolean(false);
    settle(robot);
    runIn(robot, IDLE, 10, "nothing pressed");

    // ---- L1 down: a shot, for as long as it is down.
    driver.setLeftBumperButton(true);
    driver.notifyNewData();
    settle(robot);
    runIn(robot, SCORING, 60, "L1 held");

    // ---- L1 up: over, and it stays over. This is what one press used to get wrong.
    driver.setLeftBumperButton(false);
    driver.notifyNewData();
    settle(robot);
    runIn(robot, IDLE, 100, "L1 let go");

    // ---- A tap is a tap.
    driver.setLeftBumperButton(true);
    driver.notifyNewData();
    settle(robot);
    assertTrue(SCORING.contains(robot.robotManager.getState()), "tapped: " + robot.robotManager.getState());
    driver.setLeftBumperButton(false);
    driver.notifyNewData();
    settle(robot);
    runIn(robot, IDLE, 50, "after a tap");

    // ---- Cross stops the shot with L1 still down, and L1 still down does not start it again.
    driver.setLeftBumperButton(true);
    driver.notifyNewData();
    settle(robot);
    runIn(robot, SCORING, 10, "L1 held again");
    driver.setSouthFaceButton(true);
    driver.notifyNewData();
    settle(robot);
    runIn(robot, IDLE, 10, "Cross, with L1 down");
    driver.setSouthFaceButton(false);
    driver.notifyNewData();
    settle(robot);
    runIn(robot, IDLE, 30, "Cross let go, L1 still down");
    driver.setLeftBumperButton(false);
    driver.notifyNewData();
    settle(robot);
    driver.setLeftBumperButton(true);
    driver.notifyNewData();
    settle(robot);
    runIn(robot, SCORING, 10, "L1 pressed again after Cross");
    driver.setLeftBumperButton(false);
    driver.notifyNewData();
    settle(robot);
    runIn(robot, IDLE, 10, "L1 let go");

    // ---- The operator's force shot, R1.
    operator.setRightBumperButton(true);
    operator.notifyNewData();
    settle(robot);
    runIn(robot, FORCE, 40, "operator R1 held");
    operator.setRightBumperButton(false);
    operator.notifyNewData();
    settle(robot);
    runIn(robot, IDLE, 50, "operator R1 let go");

    // ---- The operator's unjam, Triangle.
    operator.setNorthFaceButton(true);
    operator.notifyNewData();
    settle(robot);
    runIn(robot, EnumSet.of(RobotManagerState.UNJAM), 20, "operator Triangle held");
    operator.setNorthFaceButton(false);
    operator.notifyNewData();
    settle(robot);
    runIn(robot, IDLE, 50, "operator Triangle let go");

    // ---- The mode ends with L1 down: the shot ends with it, and nothing is left pressed.
    driver.setLeftBumperButton(true);
    driver.notifyNewData();
    settle(robot);
    runIn(robot, SCORING, 5, "L1 held as the mode ends");
    robot.endTeleop();
    assertEquals(RobotManagerState.IDLE, robot.robotManager.getState(), "the Drive mode ended");
    runIn(robot, IDLE, 20, "after the Drive mode");

    driver.setLeftBumperButton(false);
    driver.notifyNewData();
    Scheduler.getDefault().cancelAll();
    HAL.shutdown();
  }
}
