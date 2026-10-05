package frc.robot.managers;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.conveyor.Conveyor;
import frc.robot.deploy.Deploy;
import frc.robot.feeder.Feeder;
import frc.robot.hood.Hood;
import frc.robot.hub.HubActivity;
import frc.robot.intake.Intake;
import frc.robot.shooter.Shooter;
import java.util.EnumSet;
import java.util.Set;
import java.util.concurrent.atomic.AtomicBoolean;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;

/**
 * The drive team's rule (2026-10-04): the robot shoots only while a shoot button is pressed. Both
 * managers in simulation, driven through the calls the bindings make: a press starts its pipeline,
 * letting go ends it, and nothing but a new press starts it again. The same for the operator's force
 * shot and unjam. An autonomous routine, which has no button, keeps its latched request.
 *
 * <p>This is about which state the machine is in, not about how long the shooter takes to spin up, so
 * it asserts on states alone; {@code ShootSequenceSimTest} lets go in the middle of a real shot.
 */
class ShootOnlyWhileHeldSimTest {
  private static final Set<RobotManagerState> SCORE_OR_FEED =
      EnumSet.of(
          RobotManagerState.PREPARE_SCORE,
          RobotManagerState.SCORE,
          RobotManagerState.PREPARE_FEED,
          RobotManagerState.FEED,
          RobotManagerState.PREPARE_FALLBACK_SCORE,
          RobotManagerState.FALLBACK_SCORE,
          RobotManagerState.PREPARE_FALLBACK_FEED,
          RobotManagerState.FALLBACK_FEED);
  private static final Set<RobotManagerState> FORCE =
      EnumSet.of(RobotManagerState.PREPARE_FORCE_SCORE, RobotManagerState.FORCE_SCORE);
  /** What the robot may be in with no button down: idle, or the automatic warm-up, which feeds nothing. */
  private static final Set<RobotManagerState> NO_SHOT =
      EnumSet.of(RobotManagerState.IDLE, RobotManagerState.WARMUP_SCORE);
  private static final Set<HopperManagerState> HOPPER_FEEDING_THE_SHOOTER =
      EnumSet.of(
          HopperManagerState.SCORE,
          HopperManagerState.SCORE_AND_INTAKE,
          HopperManagerState.FEED,
          HopperManagerState.FEED_AND_INTAKE,
          HopperManagerState.UNJAMMING);

  private final AtomicBoolean hopperFull = new AtomicBoolean(false);
  private final AtomicBoolean towerSensor = new AtomicBoolean(true);
  private HopperManager hopper;
  private RobotManager robot;
  private HubActivity hub;
  private Deploy deploy;

  /** One loop, in the robot's order: RobotManager, then the hopper it has just asked. */
  private void tick() throws InterruptedException {
    Scheduler.getDefault().run();
    hub.periodic();
    deploy.periodic();
    robot.periodic();
    hopper.periodic();
    Thread.sleep(20);
  }

  /** Runs {@code loops} loops and checks, after each, that the robot is in one of {@code allowed}. */
  private void runIn(Set<RobotManagerState> allowed, int loops, String what) throws InterruptedException {
    for (int i = 0; i < loops; i++) {
      tick();
      assertTrue(allowed.contains(robot.getState()), what + ": " + robot.getState() + " at loop " + i);
      if (NO_SHOT.containsAll(allowed)) {
        assertFalse(HOPPER_FEEDING_THE_SHOOTER.contains(hopper.getState()),
            what + ": the hopper still feeds the shooter, " + hopper.getState() + " at loop " + i);
      }
    }
  }

  private static void mode(RobotMode mode) throws InterruptedException {
    DriverStationSim.setRobotMode(mode);
    DriverStationSim.notifyNewData();
    Thread.sleep(100);
  }

  @Test
  void aShotLastsOnlyAsLongAsItsButton() throws Exception {
    assert HAL.initialize(500, 0);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setDsAttached(true);
    mode(RobotMode.TELEOPERATED);

    deploy = new Deploy();
    hub = new HubActivity();
    hopper = new HopperManager(deploy, new Intake(), new Conveyor(), new Feeder(), hopperFull::get, towerSensor::get);
    robot = new RobotManager(hopper, new Hood(), new Shooter(), hub);
    robot.teleopInit();
    runIn(NO_SHOT, 5, "nothing pressed");

    // --- The driver's shoot button. ---
    robot.holdShoot(true);
    assertEquals(RobotManagerState.PREPARE_SCORE, robot.getState(), "the press asks for a shot");
    runIn(SCORE_OR_FEED, 40, "held, the request stands");
    robot.holdShoot(false);
    assertEquals(RobotManagerState.IDLE, robot.getState(), "let go: idle at once, not a loop later");
    runIn(NO_SHOT, 40, "let go, the robot does not shoot");

    // The automatic warm-up stays: a full hopper in our zone spins the shooter up with no button, and
    // feeds nothing. Pressed, it becomes a shot; let go, it is a warm-up again.
    hopperFull.set(true);
    tick();
    assertEquals(RobotManagerState.WARMUP_SCORE, robot.getState());
    robot.holdShoot(true);
    runIn(SCORE_OR_FEED, 10, "held from the warm-up");
    robot.holdShoot(false);
    runIn(NO_SHOT, 40, "let go with a full hopper: warm, and not shooting");
    assertEquals(RobotManagerState.WARMUP_SCORE, robot.getState());
    hopperFull.set(false);
    runIn(NO_SHOT, 3, "the hopper no longer full");

    // A request from code, with no button down, does not outlive the loop: the latch is gone.
    robot.prepareScoreRequest();
    runIn(NO_SHOT, 5, "a request nobody holds");
    robot.prepareScoreOrFeedRequest();
    runIn(NO_SHOT, 5, "a request nobody holds");

    // Cross stops the shot with the button still down, and the button still down does not restart it.
    robot.holdShoot(true);
    runIn(SCORE_OR_FEED, 5, "held");
    robot.idleRequest();
    runIn(NO_SHOT, 20, "stopped with the button down");
    robot.holdShoot(true); // the binding reports the same level again: not a press
    runIn(NO_SHOT, 5, "still down is not a new press");
    robot.holdShoot(false);
    robot.holdShoot(true);
    runIn(SCORE_OR_FEED, 5, "pressed again, it shoots again");
    robot.holdShoot(false);
    runIn(NO_SHOT, 5, "let go");

    // --- The operator's force shot. ---
    robot.holdForceShoot(true);
    assertEquals(RobotManagerState.PREPARE_FORCE_SCORE, robot.getState());
    runIn(FORCE, 40, "the force shot, held");
    robot.holdForceShoot(false);
    assertEquals(RobotManagerState.IDLE, robot.getState(), "the force shot ends when it is let go");
    runIn(NO_SHOT, 40, "the force shot, let go");

    // The driver's button does not keep the operator's force shot running, which skips every interlock.
    robot.holdShoot(true);
    robot.holdForceShoot(true);
    runIn(FORCE, 5, "the force shot takes over");
    robot.holdForceShoot(false);
    runIn(NO_SHOT, 10, "the force shot let go, with the driver's button still down");
    robot.holdShoot(false);

    // --- The unjam is a tap (the drive team, 2026-10-05): it runs for its time and ends by itself. ---
    double tapped = org.wpilib.system.Timer.getTimestamp();
    robot.tapUnjam(0.5);
    runIn(EnumSet.of(RobotManagerState.UNJAM), 5, "unjam, tapped");
    assertEquals(HopperManagerState.UNJAMMING, hopper.getState());
    while (robot.getState() == RobotManagerState.UNJAM) {
      assertTrue(org.wpilib.system.Timer.getTimestamp() - tapped < 2.0, "a 0.5 s tap is still unjamming");
      tick();
    }
    double ran = org.wpilib.system.Timer.getTimestamp() - tapped;
    assertTrue(ran >= 0.5 && ran < 0.8, "the tap ran its 0.5 s and one loop at most past it: " + ran);
    runIn(NO_SHOT, 10, "unjam, over on its own");
    assertNotEquals(HopperManagerState.UNJAMMING, hopper.getState());
    // A second tap while it runs starts the time again; ending the Drive mode ends it at once.
    robot.tapUnjam(0.5);
    runIn(EnumSet.of(RobotManagerState.UNJAM), 10, "unjam, tapped again");
    robot.tapUnjam(0.5);
    runIn(EnumSet.of(RobotManagerState.UNJAM), 5, "and again: the time starts over");
    robot.endUnjam();
    assertEquals(RobotManagerState.IDLE, robot.getState(), "the Drive mode ended");
    runIn(NO_SHOT, 10, "unjam, ended");

    // --- Autonomous has no button: a routine's request stands until the routine idles it. ---
    mode(RobotMode.AUTONOMOUS);
    assertTrue(RobotState.isAutonomous(), "the simulated Driver Station is in autonomous");
    robot.prepareScoreRequest();
    runIn(SCORE_OR_FEED, 40, "an autonomous routine's request");
    // Teleop starts with the request still standing and nothing held: it ends there.
    mode(RobotMode.TELEOPERATED);
    assertFalse(RobotState.isAutonomous());
    runIn(NO_SHOT, 5, "autonomous is over and no button is down");

    Scheduler.getDefault().cancelAll();
    Scheduler.getDefault().cancelAll();
    HAL.shutdown();
  }
}
