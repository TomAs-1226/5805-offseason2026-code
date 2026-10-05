package frc.robot;

import static org.junit.jupiter.api.Assertions.assertTrue;

import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.command3.Scheduler;
import frc.robot.conveyor.Conveyor;
import frc.robot.deploy.Deploy;
import frc.robot.feeder.Feeder;
import frc.robot.hood.Hood;
import frc.robot.hub.HubActivity;
import frc.robot.intake.Intake;
import frc.robot.managers.HopperManager;
import frc.robot.managers.RobotManager;
import frc.robot.shooter.Shooter;
import java.util.concurrent.atomic.AtomicBoolean;
import org.junit.jupiter.api.Test;

/**
 * The whole robot, end to end, in simulation: home both mechanisms, intake a (pretend) ball, spin
 * up, and shoot. This exercises every subsystem and both managers through their real request
 * surface — the same calls the driver bindings make — and asserts the observable milestones in
 * order. Sensors are AtomicBooleans so the test plays the role of the ball.
 */
class ShootSequenceSimTest {
  private final AtomicBoolean hopperFull = new AtomicBoolean(false);
  private final AtomicBoolean towerSensor = new AtomicBoolean(false);

  @Test
  void homesIntakesSpinsUpAndShoots() throws Exception {
    assert HAL.initialize(500, 0);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
    DriverStationSim.notifyNewData();
    Thread.sleep(100);

    var intake = new Intake();
    var conveyor = new Conveyor();
    var feeder = new Feeder();
    var hood = new Hood();
    var shooter = new Shooter();
    var deploy = new Deploy();
    var hub = new HubActivity();
    var hopper =
        new HopperManager(deploy, intake, conveyor, feeder, hopperFull::get, towerSensor::get);
    var robot = new RobotManager(hopper, hood, shooter, hub);

    Runnable tick =
        () -> {
          Scheduler.getDefault().run();
          hub.periodic();
          deploy.periodic();
          hopper.periodic();
          robot.periodic();
        };

    // --- Phase 1: homing. Both mechanisms refuse position requests until homed. ---
    robot.homeShooterHoodRequest();
    hopper.homeDeployRequest();
    for (int i = 0; i < 100 && !(hood.hasHomed() && deploy.hasHomed()); i++) {
      tick.run();
      Thread.sleep(20);
    }
    assertTrue(hood.hasHomed(), "hood did not home");
    assertTrue(deploy.hasHomed(), "deploy did not home");

    // --- Phase 2: intake. Driver holds intake; deploy must leave stow before rollers run. ---
    hopper.setDriverWantsIntake(true);
    for (int i = 0; i < 100 && !hopper.isIntaking(); i++) {
      tick.run();
      Thread.sleep(20);
    }
    assertTrue(hopper.isIntaking(), "hopper never entered intaking");

    // The interlock that 581's recent commits hardened: rollers only run once deploy is out.
    assertTrue(
        !deploy.isFullyStowed(), "intaking while deploy fully stowed — the stow interlock failed");

    // The ball arrives: hopper fills, tower sensor sees fuel at the shooter.
    hopperFull.set(true);
    towerSensor.set(true);
    hopper.setDriverWantsIntake(false);
    for (int i = 0; i < 50; i++) {
      tick.run();
      Thread.sleep(20);
    }

    // --- Phase 3: prepare + shoot. The driver's shoot button, pressed and held. ---
    robot.holdShoot(true);
    boolean scored = false;
    for (int i = 0; i < 300; i++) {
      tick.run();
      Thread.sleep(20);
      // Observable definition of "shooting": the manager is in SCORE with the shooter at speed
      // and the feeder driving fuel up (its measured speed signal ramps through the Phoenix
      // filter, so > 0.3 of full is the reliable in-window observable — commanded is 10 V).
      if (robot.getState() == frc.robot.managers.RobotManagerState.SCORE
          && shooter.atSpeed()
          && feeder.getMechanism().getSpeed() > 0.3) {
        scored = true;
        break;
      }
      if (i % 50 == 0) {
        System.out.printf(
            "i=%3d robot=%s hopper=%s shooterRps=%.1f atSpeed=%b hoodDeg=%.1f hoodAtGoal=%b feederSpd=%.2f hubActive=%b%n",
            i,
            robot.getState(),
            hopper.getState(),
            shooter.getVelocityRps(),
            shooter.atSpeed(),
            hood.getAngleDeg(),
            hood.atGoal(),
            feeder.getMechanism().getSpeed(),
            hub.isHubActive());
      }
    }

    assertTrue(scored, "the robot never reached the shooting state (see state trace above)");

    // --- Phase 3b: the drive team's rule. Let go in the middle of the shot and it ends: the manager
    // idles at once, the hopper stops feeding the next loop, and the feeder runs down. The hopper
    // still reads full, so the automatic warm-up may keep the shooter spinning - it feeds nothing.
    robot.holdShoot(false);
    assertTrue(
        robot.getState() == frc.robot.managers.RobotManagerState.IDLE,
        "let go of the shoot button and the robot was still in " + robot.getState());
    boolean feederStopped = false;
    for (int i = 0; i < 100; i++) {
      tick.run();
      Thread.sleep(20);
      var state = robot.getState();
      assertTrue(
          state == frc.robot.managers.RobotManagerState.IDLE
              || state == frc.robot.managers.RobotManagerState.WARMUP_SCORE,
          "nobody holds the shoot button and the robot is in " + state);
      // The test ticks the hopper before the manager, so the hopper hears of the idle a loop late.
      if (i > 0) {
        var hopperState = hopper.getState();
        assertTrue(
            hopperState != frc.robot.managers.HopperManagerState.SCORE
                && hopperState != frc.robot.managers.HopperManagerState.SCORE_AND_INTAKE,
            "nobody holds the shoot button and the hopper is in " + hopperState);
      }
      feederStopped = feeder.getMechanism().getSpeed() < 0.05;
    }
    assertTrue(
        feederStopped,
        "the feeder was still running two seconds after the shoot button was let go: "
            + feeder.getMechanism().getSpeed());

    // Pressed again, it shoots again - and the hub gate below runs on that held request.
    robot.holdShoot(true);
    boolean scoredAgain = false;
    for (int i = 0; i < 300 && !scoredAgain; i++) {
      tick.run();
      Thread.sleep(20);
      scoredAgain =
          (robot.getState() == frc.robot.managers.RobotManagerState.SCORE
                  && feeder.getMechanism().getSpeed() > 0.3)
              // The hub may have gone off meanwhile; then the held request waits, which phase 4 checks.
              || (!hub.isHubActive()
                  && robot.getState() == frc.robot.managers.RobotManagerState.PREPARE_SCORE);
    }
    assertTrue(scoredAgain, "pressed again, the robot did not go back to shooting: " + robot.getState());

    // --- Phase 4: the hub gate. The 2026 hub alternates on a real-time shift schedule; once it
    // goes inactive the manager must abort the shot back to PREPARE_SCORE rather than waste fuel.
    boolean aborted = false;
    for (int i = 0; i < 600 && !aborted; i++) {
      tick.run();
      Thread.sleep(20);
      aborted =
          !hub.isHubActive()
              && robot.getState() == frc.robot.managers.RobotManagerState.PREPARE_SCORE;
    }

    Scheduler.getDefault().cancelAll();
    Scheduler.getDefault().cancelAll();
    HAL.shutdown();

    assertTrue(
        aborted,
        "hub went inactive but the manager kept shooting — the hub-active gate is not aborting");
  }
}
