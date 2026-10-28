package frc.robot.managers;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.conveyor.Conveyor;
import frc.robot.config.DSOptions;
import frc.robot.deploy.Deploy;
import frc.robot.feeder.Feeder;
import frc.robot.hood.Hood;
import frc.robot.hub.HubActivity;
import frc.robot.intake.Intake;
import frc.robot.shooter.Shooter;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.networktables.NetworkTableInstance;

/** Actual hopper requests on a deterministic clock: one continuous inward profile, including gate pauses and unavailable feedback. */
class ShuffleTest {
  private static double clock;
  private static RecordingDeploy deploy;
  private static HopperManager hopper;
  private static RobotManager robot;
  private static RecordingFeeder feeder;
  private static boolean hopperFull;
  private static RecordingIntake intake;

  /** Observe targets without pretending simulated motors validate real rack motion. */
  private static class RecordingDeploy extends Deploy {
    double measured = 9.3;
    double goal;
    boolean feedbackTrusted;
    double leaderFeedback, followerFeedback;
    @Override public PositionFeedback getPositionFeedback() {
      return new PositionFeedback(leaderFeedback, followerFeedback, feedbackTrusted);
    }
    @Override public double getLengthInches() { return measured; }
    @Override public boolean isFullyStowed() { return measured <= Deploy.STOW_LENGTH_INCHES; }
    @Override public void setLengthInches(double inches) { goal = inches; }
    @Override public void periodic() {}
  }

  private static class RecordingFeeder extends Feeder {
    boolean staging;
    boolean shooting;
    @Override public void ballFilling() { staging = true; }
    @Override public void shoot() { shooting = true; }
    @Override public void idle() { staging = false; shooting = false; }
  }

  private static class RecordingIntake extends Intake {
    boolean assisting;
    boolean shooting;
    @Override public void retractAssist() { assisting = true; shooting = false; }
    @Override public void shoot() { assisting = false; shooting = true; }
    @Override public void idle() { assisting = false; shooting = false; }
  }

  @BeforeAll
  static void setUpHardware() {
    assertTrue(HAL.initialize());
    deploy = new RecordingDeploy();
    feeder = new RecordingFeeder();
    intake = new RecordingIntake();
    hopper = new HopperManager(deploy, intake, new Conveyor(), feeder,
        () -> hopperFull, () -> DSOptions.USE_TOWER_SENSOR.get(), () -> clock);
    robot = new RobotManager(hopper, new Hood(), new Shooter(), new HubActivity());
  }

  @BeforeEach
  void reset() {
    clock = 0.0;
    hopperFull = false;
    robot.holdScore(false);
    robot.idleRequest();
    hopper.setOperatorWantsStow(false);
    hopper.setDriverWantsIntake(false);
    hopper.setDriverWantsEject(false);
    hopper.idleRequest();
    deploy.measured = 9.3;
    deploy.feedbackTrusted = false;
    deploy.leaderFeedback = deploy.followerFeedback = 9.3;
    deploy.goal = Double.NaN;
    NetworkTableInstance.getDefault().getEntry("/Catalyst/Numbers/Hopper/ShuffleInInches").setDouble(7.0);
    NetworkTableInstance.getDefault().getEntry("/Catalyst/Numbers/Hopper/ShuffleSecondsPerStroke").setDouble(3.0);
  }

  private void scoreAt(double seconds) {
    clock = seconds;
    hopper.scoreRequest();
    hopper.periodic();
  }

  @Test
  void shootingWaitsBeforeAgitatingWithoutDelayingFeedingEvenWithInstantSweep() {
    NetworkTableInstance.getDefault().getEntry("/Catalyst/Numbers/Hopper/ShuffleSecondsPerStroke")
        .setDouble(0);
    scoreAt(0);
    assertEquals(9.3, deploy.goal, 1e-9);
    assertTrue(feeder.shooting, "ready feeding starts before carriage agitation");
    assertFalse(intake.assisting);
    assertFalse(intake.shooting);
    scoreAt(.19);
    assertEquals(9.3, deploy.goal, 1e-9, "even a zero-duration sweep honors the settling delay");
    assertFalse(intake.assisting);
    scoreAt(.20);
    assertEquals(7, deploy.goal, 1e-9);
    assertTrue(feeder.shooting);
  }

  @Test
  void nearSpeedDelayFreezesOnReadinessLossAndCarriesIntoReadyScoring() {
    hopper.prepareScoreRequest(true);
    hopper.periodic();
    clock = .10;
    hopper.prepareScoreRequest(true);
    hopper.periodic();
    assertEquals(9.3, deploy.goal, 1e-9);
    assertFalse(intake.assisting);
    assertFalse(feeder.shooting);
    clock = .15;
    hopper.prepareScoreRequest(false);
    hopper.periodic();
    clock = 100;
    hopper.prepareScoreRequest(true);
    hopper.periodic();
    clock = 100.09;
    hopper.periodic();
    assertEquals(9.3, deploy.goal, 1e-9, "the long unready pause does not consume the delay");
    assertFalse(intake.assisting);
    clock = 100.11;
    hopper.periodic();
    assertEquals(9.3 - (2.3 / 3) * .85 * .01, deploy.goal, 1e-9);
    assertTrue(intake.assisting);
    assertFalse(feeder.shooting);
    double beforeReady = deploy.goal;
    scoreAt(100.11);
    assertEquals(beforeReady, deploy.goal, 1e-9, "SCORE does not restart the delay or advance twice");
    assertTrue(feeder.shooting);
  }

  @Test
  void continuousNominalSweepFreezesAcrossReadinessPauses() {
    assertEquals(0.65, HopperManager.DEFAULT_SCORE_SWEEP_SECONDS, 1e-9);
    var duration = NetworkTableInstance.getDefault()
        .getEntry("/Catalyst/Numbers/Hopper/ShuffleSecondsPerStroke");
    duration.setDouble(HopperManager.DEFAULT_SCORE_SWEEP_SECONDS);
    deploy.measured = Deploy.MAX_LENGTH_INCHES;
    scoreAt(0.0);
    assertEquals(11.8, deploy.goal, 1e-9);
    scoreAt(.525);
    assertEquals(9.76, deploy.goal, 1e-9, "the continuous stroke runs 15% slower than the saved reference pace");
    assertTrue(intake.assisting);
    duration.setDouble(3.0); // A live edit must not alter the stroke already sampled.
    clock = 8.0;
    hopper.prepareScoreRequest(true);
    hopper.periodic();
    assertEquals(9.76, deploy.goal, 1e-9, "once feeding starts a readiness pause holds progress");
    assertFalse(intake.assisting);
    assertFalse(intake.shooting, "a readiness pause stops the endpoint feed assist too");
    assertFalse(feeder.shooting);
    scoreAt(8.0);
    assertEquals(9.76, deploy.goal, 1e-9, "resuming neither jumps forward nor re-extends");
    scoreAt(8.525);
    assertEquals(7.0, deploy.goal, 1e-9, "finishes after the retained 85% reference pace");
    scoreAt(30.0);
    assertEquals(7.0, deploy.goal, 1e-9, "one completed stroke stays at the bumper-clearance boundary");
    assertFalse(intake.assisting);
    assertTrue(intake.shooting, "normal SCORE keeps pushing Fuel inward after the sequence");
    clock = 31.0;
    hopper.prepareScoreRequest(true);
    hopper.periodic();
    assertEquals(7.0, deploy.goal, 1e-9);
    assertFalse(intake.shooting);
    assertFalse(feeder.shooting);
    scoreAt(32.0);
    assertEquals(7.0, deploy.goal, 1e-9, "resuming a completed shot never re-extends the rack");
    assertTrue(intake.shooting);
  }

  @Test
  void widerIntakeOpeningDoesNotJumpInwardAtSweepStartOrChangeCompressionEnd() {
    NetworkTableInstance.getDefault().getEntry("/Catalyst/Numbers/Hopper/ShuffleSecondsPerStroke")
        .setDouble(1.2);
    deploy.measured = Deploy.DEPLOYED_LENGTH_INCHES;
    scoreAt(0);
    assertEquals(12.60, deploy.goal, 1e-9, "the sweep starts at the actual deployed position");
    scoreAt(.8);
    assertEquals(10.22, deploy.goal, 1e-9, "the continuous reduced pace starts from the actual opening");
    scoreAt(1.7);
    assertEquals(7.0, deploy.goal, 1e-9, "fully-out offset never changes inward compression");
    scoreAt(30);
    assertEquals(7.0, deploy.goal, 1e-9);
  }

  @Test
  void nearSpeedPreparationStartsTheSweepWithoutFeedingTheShooter() {
    NetworkTableInstance.getDefault().getEntry("/Catalyst/Numbers/Hopper/ShuffleSecondsPerStroke").setDouble(2.4);
    hopper.prepareScoreRequest(false);
    hopper.periodic();
    clock = 1.0;
    hopper.prepareScoreRequest(true);
    hopper.periodic();
    clock = 2.2;
    hopper.prepareScoreRequest(true);
    hopper.periodic();
    assertEquals(8.485416666666667, deploy.goal, 1e-9, "the near-speed stage advances the single inward sweep");
    assertTrue(intake.assisting);
    assertFalse(feeder.shooting);
    scoreAt(2.2);
    assertEquals(8.485416666666667, deploy.goal, 1e-9, "full readiness does not restart compaction");
    clock = 12.0;
    hopper.prepareScoreRequest(true);
    hopper.periodic();
    assertEquals(8.485416666666667, deploy.goal, 1e-9, "after feeding begins, even near-speed pauses must freeze");
    assertFalse(feeder.shooting);
    assertFalse(intake.assisting);
    scoreAt(12.0);
    scoreAt(14.0);
    assertEquals(7.0, deploy.goal, 1e-9);
  }

  @Test
  void preparationWaitsForReadinessThenSettlesBeforeOneSweep() {
    hopper.prepareScoreRequest();
    hopper.periodic();
    clock = 1.5;
    hopper.prepareScoreRequest();
    hopper.periodic();
    assertEquals(9.3, deploy.goal, 1e-9, "no inward sweep during flywheel spin-up");
    assertFalse(feeder.shooting, "preparation must never feed an unready shooter");
    assertFalse(intake.assisting);
    scoreAt(1.5);
    scoreAt(3.0);
    assertEquals(8.452833333333334, deploy.goal, 1e-9, "the sweep advances after its ready-active settling delay");
    assertTrue(feeder.shooting);
    clock = 12.0;
    hopper.prepareScoreRequest();
    hopper.periodic();
    assertEquals(8.452833333333334, deploy.goal, 1e-9, "a later readiness interruption freezes progress");
    assertFalse(feeder.shooting);
    assertFalse(intake.assisting);
    scoreAt(12.0);
    scoreAt(14.5);
    assertEquals(7.0, deploy.goal, 1e-9);
  }

  @Test
  void slightlyFasterSweepKeepsTheSameEndpoint() {
    NetworkTableInstance.getDefault().getEntry("/Catalyst/Numbers/Hopper/ShuffleSecondsPerStroke").setDouble(1.8);
    scoreAt(0.0);
    scoreAt(0.9);
    assertEquals(8.539722222222222, deploy.goal, 1e-9);
    scoreAt(2.4);
    assertEquals(7.0, deploy.goal, 1e-9);
    scoreAt(30.0);
    assertEquals(7.0, deploy.goal, 1e-9, "the faster stroke still finishes only once");
  }

  @Test
  void untrustedPositionsKeepTheContinuousStrokeInwardOnlyAndThenHoldForTheWholeShot() {
    scoreAt(0.0);
    assertEquals(9.3, deploy.goal, 1e-9, "hold the measured length through the settling delay");
    scoreAt(1.5);
    assertEquals(8.452833333333334, deploy.goal, 1e-9, "the continuous stroke runs at 85% of the saved reference pace");
    assertTrue(intake.assisting, "the existing inward roller assist runs during the sweep");
    double previous = deploy.goal;
    for (int i = 0; i <= 800; i++) {
      scoreAt(1.5 + i * 0.02);
      assertTrue(deploy.goal <= previous + 1e-9, "unavailable paired feedback never introduces an outward target");
      assertTrue(deploy.goal >= 7.0, "retain the Fuel-safe endpoint, not the 5-inch stow");
      previous = deploy.goal;
    }
    assertEquals(7.0, deploy.goal, 1e-9);
    assertFalse(intake.assisting, "the inward assist stops when the one sweep is complete");
    assertTrue(intake.shooting, "the separate existing shooting assist keeps Fuel flowing inward");
  }

  @Test
  void longShootingGatePauseHoldsProgressAndDoesNotRearm() {
    scoreAt(0.0);
    scoreAt(1.5);
    assertEquals(8.452833333333334, deploy.goal, 1e-9);
    hopper.idleRequest(); // RobotManager's PREPARE gate: not the end of the held shot.
    clock = 12.0;
    hopper.periodic();
    assertEquals(8.452833333333334, deploy.goal, 1e-9, "idle-deployed must not yank it out during a gate pause");
    hopper.setOperatorWantsStow(true);
    hopper.idleRequest();
    hopper.periodic();
    assertEquals(8.452833333333334, deploy.goal, 1e-9, "idle-stowed must not shortcut the slow sweep either");
    scoreAt(12.0);
    assertEquals(8.452833333333334, deploy.goal, 1e-9, "resume at the old target, not a new stroke or time jump");
    scoreAt(14.5);
    assertEquals(7.0, deploy.goal, 1e-9);
    hopper.idleRequest();
    clock = 30.0;
    hopper.periodic();
    scoreAt(30.0);
    assertEquals(7.0, deploy.goal, 1e-9, "a completed sweep stays completed across later pauses");
  }

  @Test
  void releasingShootResetsAndANewPressGetsOneNewSweep() {
    robot.holdScore(true);
    scoreAt(0.0);
    scoreAt(3.8);
    assertEquals(7.0, deploy.goal, 1e-9);
    robot.holdScore(false);
    robot.periodic();
    hopper.periodic();
    assertNotEquals(HopperManagerState.SCORE, hopper.getState(), "release stops the shooting pipeline");
    assertFalse(intake.shooting, "release stops the sustained endpoint shooting assist");
    assertEquals(Deploy.DEPLOYED_LENGTH_INCHES, deploy.goal, 1e-9, "ordinary idle intent resumes after release");
    robot.holdScore(true);
    scoreAt(4.0);
    assertEquals(9.3, deploy.goal, 1e-9, "a new shot starts its own sweep at the measured position");
    scoreAt(5.5);
    assertEquals(8.452833333333334, deploy.goal, 1e-9);
  }

  @Test
  void beastModeKeepsTheCarriageSettlingDelayAndStillSweepsSlowly() {
    hopper.scoreRequest(true);
    hopper.periodic();
    assertEquals(9.3, deploy.goal, 1e-9);
    clock = 1.5;
    hopper.scoreRequest(true);
    hopper.periodic();
    assertEquals(8.452833333333334, deploy.goal, 1e-9);
    clock = 20.0;
    hopper.periodic();
    assertEquals(7.0, deploy.goal, 1e-9);
  }

  @Test
  void liveChangesCannotReverseTheActiveSweep() {
    scoreAt(0.0);
    scoreAt(1.5);
    NetworkTableInstance.getDefault().getEntry("/Catalyst/Numbers/Hopper/ShuffleInInches").setDouble(10.0);
    NetworkTableInstance.getDefault().getEntry("/Catalyst/Numbers/Hopper/ShuffleSecondsPerStroke").setDouble(1.0);
    scoreAt(3.8);
    assertEquals(7.0, deploy.goal, 1e-9, "parameters are sampled once at the start");
  }

  @Test
  void releasingDuringAGatePauseRestoresTheIdleTarget() {
    robot.holdScore(true);
    scoreAt(0.0);
    scoreAt(1.5);
    hopper.idleRequest();
    assertEquals(8.452833333333334, deploy.goal, 1e-9);
    robot.holdScore(false);
    robot.periodic();
    hopper.periodic();
    assertEquals(Deploy.DEPLOYED_LENGTH_INCHES, deploy.goal, 1e-9);
  }

  @Test
  void alreadyBelowTheBumperFloorCannotBeCommandedFurtherIn() {
    deploy.measured = 6.5;
    scoreAt(0.0);
    assertEquals(7.0, deploy.goal, 1e-9, "bumper clearance outranks a below-floor starting position");
    clock = 20.0;
    hopper.periodic();
    assertEquals(7.0, deploy.goal, 1e-9);
  }

  @Test
  void intakeEjectUnjamAndHomingCancelTheOldSweep() {
    Runnable[] interruptions = {
        () -> hopper.setDriverWantsIntake(true),
        () -> hopper.setDriverWantsEject(true),
        hopper::unjamRequest,
        hopper::homeDeployRequest
    };
    for (Runnable interrupt : interruptions) {
      reset();
      scoreAt(0.0);
        scoreAt(1.5);
      interrupt.run();
      hopper.idleRequest();
      hopper.periodic();
      hopper.setDriverWantsIntake(false);
      hopper.setDriverWantsEject(false);
      hopper.idleRequest();
      hopper.periodic();
      assertEquals(Deploy.DEPLOYED_LENGTH_INCHES, deploy.goal, 1e-9,
          "an actual override must not leave a paused score latched in idle");
      scoreAt(4.0);
        assertEquals(9.3, deploy.goal, 1e-9, "the next shot gets one fresh sweep");
      scoreAt(5.5);
      assertEquals(8.452833333333334, deploy.goal, 1e-9);
    }
  }

  @Test
  void disabledManagerAndTeleopStartEndTheOldShot() {
    robot.holdScore(true);
    scoreAt(0.0);
    scoreAt(1.5);
    // HAL starts disabled in this deterministic fixture. A held level must not preserve a shot.
    robot.periodic();
    hopper.periodic();
    assertNotEquals(HopperManagerState.SCORE, hopper.getState());
    assertEquals(Deploy.DEPLOYED_LENGTH_INCHES, deploy.goal, 1e-9);
    robot.holdScore(false);
    robot.teleopInit();
    robot.holdScore(true);
    scoreAt(4.0);
    assertEquals(9.3, deploy.goal, 1e-9);
    scoreAt(5.5);
    assertEquals(8.452833333333334, deploy.goal, 1e-9);
  }

  @Test
  void absentRobotTowerSensorDefaultsOffAndCannotStagePhantomFuel() throws InterruptedException {
    assertFalse(DSOptions.USE_TOWER_SENSOR.get());
    hopperFull = true;
    // The existing falling-edge tower debounce begins at its true baseline for 0.25 s.
    hopper.periodic();
    Thread.sleep(300);
    hopper.periodic();
    assertTrue(feeder.staging, "an unconnected sensor must not claim Fuel is already at the shooter");
  }

  @Test
  void everyStowRetainsTheBumperClearanceIncludingAutoAndAnEmptyHopper() {
    assertEquals(7.0, hopper.stowTargetInches(false, false), 1e-9);
    assertEquals(7.0, hopper.stowTargetInches(true, false), 1e-9);
    assertEquals(7.0, hopper.stowTargetInches(true, true), 1e-9);
  }

  @Test
  void aLiveEndpointCannotCommandTheKnownFuelCrushingStow() {
    NetworkTableInstance.getDefault().getEntry("/Catalyst/Numbers/Hopper/ShuffleInInches").setDouble(5.0);
    deploy.measured = 11.8;
    scoreAt(0.0);
    scoreAt(3.8);
    assertEquals(7.0, deploy.goal, 1e-9);
  }

  private void pairedPosition(double inches) {
    deploy.measured = inches;
    deploy.leaderFeedback = deploy.followerFeedback = inches;
    deploy.feedbackTrusted = true;
  }

  @Test
  void continuousShotPassesTheFormerResetPointWithoutPausingOrReopening() {
    NetworkTableInstance.getDefault().getEntry("/Catalyst/Numbers/Hopper/ShuffleSecondsPerStroke").setDouble(.65);
    pairedPosition(11.8);
    scoreAt(0);
    scoreAt(.20);
    double previous = deploy.goal;
    boolean passedFormerResetPoint = false;
    for (int i = 1; i <= 40; i++) {
      pairedPosition(previous);
      scoreAt(.20 + i * .02);
      assertTrue(deploy.goal >= 7 && deploy.goal <= previous, "the shot has no outward reset");
      if (deploy.goal > 7) {
        assertEquals((4.8 / .65) * .85 * .02, previous - deploy.goal, 1e-9,
            "the same pace continues through the former midpoint without a wait");
        assertTrue(intake.assisting);
      }
      passedFormerResetPoint |= deploy.goal < 8.92;
      assertTrue(feeder.shooting, "continuous agitation never inserts a feeding pause");
      previous = deploy.goal;
    }
    assertTrue(passedFormerResetPoint);
    assertEquals(7, deploy.goal, 1e-9);
    assertTrue(intake.shooting, "normal endpoint assist remains after the one continuous stroke");
    scoreAt(20);
    assertEquals(7, deploy.goal, 1e-9, "holding shoot never starts another stroke");
  }

  @Test
  void aReadinessPauseHoldsTheContinuousStrokeAndResumesAtTheSamePace() {
    NetworkTableInstance.getDefault().getEntry("/Catalyst/Numbers/Hopper/ShuffleSecondsPerStroke").setDouble(.65);
    pairedPosition(11.8);
    scoreAt(0);
    scoreAt(.6);
    double paused = deploy.goal;
    hopper.prepareScoreRequest(true);
    clock = 10;
    hopper.periodic();
    assertEquals(paused, deploy.goal, 1e-9);
    assertFalse(intake.assisting);
    assertFalse(feeder.shooting);
    scoreAt(10);
    assertEquals(paused, deploy.goal, 1e-9);
    scoreAt(10.1);
    assertEquals(paused - (4.8 / .65) * .85 * .1, deploy.goal, 1e-9);
    scoreAt(10.5);
    assertEquals(7, deploy.goal, 1e-9);
  }
}
