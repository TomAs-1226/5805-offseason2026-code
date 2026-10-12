package frc.robot.managers;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.conveyor.Conveyor;
import frc.robot.deploy.Deploy;
import frc.robot.feeder.Feeder;
import frc.robot.intake.Intake;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;

/** Bulk hopper occupancy must not masquerade as a staged ball and stop intake transport. */
class HopperIntakeTest {
  private static RecordingDeploy deploy;
  private static RecordingConveyor conveyor;
  private static RecordingFeeder feeder;
  private static RecordingIntake intake;
  private static HopperManager hopper;
  private static boolean full;
  private static boolean occupied;

  private static class RecordingDeploy extends Deploy {
    boolean stowed;
    boolean homed = true;
    @Override public boolean hasHomed() { return homed; }
    double lastLengthInches;
    @Override public boolean isFullyStowed() { return stowed; }
    @Override public void setLengthInches(double inches) { lastLengthInches = inches; }
    @Override public void periodic() {}
  }

  private static class RecordingIntake extends Intake {
    String request;
    int collectionCalls;
    @Override public void intake() { request = "intake"; collectionCalls++; }
    @Override public void intakeWithoutJamRecovery() { request = "intake-forward"; collectionCalls++; }
    @Override public void idle() { request = "idle"; }
    @Override public void eject() { request = "eject"; }
    @Override public void shoot() { request = "shoot"; }
    @Override public void retractAssist() { request = "retract"; }
  }

  private static class RecordingConveyor extends Conveyor {
    String request;
    @Override public void intakeAssist() { request = "assist"; }
    @Override public void ballFilling() { request = "stage"; }
    @Override public void idle() { request = "idle"; }
  }

  private static class RecordingFeeder extends Feeder {
    String request;
    @Override public void intaking() { request = "reverse"; }
    @Override public void ballFilling() { request = "stage"; }
    @Override public void shoot() { request = "shoot"; }
    @Override public void idle() { request = "idle"; }
  }

  @BeforeAll
  static void setUp() {
    assertTrue(HAL.initialize());
    deploy = new RecordingDeploy();
    conveyor = new RecordingConveyor();
    feeder = new RecordingFeeder();
    intake = new RecordingIntake();
    hopper = new HopperManager(deploy, intake, conveyor, feeder,
        () -> full, () -> occupied, () -> 0.0);
  }

  @BeforeEach
  void reset() throws InterruptedException {
    mode(RobotMode.TELEOPERATED, false);
    hopper.setCollectionPrespin(() -> false);
    full = false;
    occupied = true;
    deploy.stowed = false;
    deploy.homed = true;
    hopper.setDriverWantsIntake(false);
    hopper.setDriverWantsEject(false);
    hopper.setWantsSafeStow(false);
    hopper.setAutonomousCollectionRequested(false);
    hopper.setOperatorWantsStow(true);
    hopper.idleRequest();
    hopper.setOperatorWantsStow(false);
    hopper.idleRequest();
    hopper.periodic();
  }

  private static void mode(RobotMode mode, boolean enabled) throws InterruptedException {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.setRobotMode(mode);
    DriverStationSim.notifyNewData();
    Thread.sleep(100);
  }

  @AfterEach
  void restoreDriverStation() throws InterruptedException {
    mode(RobotMode.TELEOPERATED, false);
  }

  @Test
  void comboReachAppliesWhileHeldAndIdleUntilRetractThenNextIntakeUsesDefault() {
    hopper.setDriverWantsIntake(true);
    hopper.requestIntakeReach(true, false, true);
    hopper.periodic();
    assertEquals(12.65, deploy.lastLengthInches, 1e-9);
    hopper.requestIntakeReach(true, true, false);
    hopper.periodic();
    assertEquals(12.75, deploy.lastLengthInches, 1e-9);
    hopper.requestIntakeReach(true, true, true);
    hopper.periodic();
    assertEquals(12.75, deploy.lastLengthInches, 1e-9, "both clicks select the max without accumulating");
    hopper.setDriverWantsIntake(false);
    hopper.requestIntakeReach(false, false, false);
    hopper.periodic();
    assertEquals(12.75, deploy.lastLengthInches, 1e-9, "idle stays at this deployment's reach");
    hopper.setOperatorWantsStow(true);
    hopper.periodic();
    assertEquals(7, deploy.lastLengthInches, 1e-9);
    hopper.setOperatorWantsStow(false);
    hopper.setDriverWantsIntake(true);
    hopper.periodic();
    assertEquals(12.55, deploy.lastLengthInches, 1e-9);
  }

  @Test
  void autonomousCollectionAndSafeStowClearTemporaryTeleopReach() {
    hopper.requestIntakeReach(true, true, true);
    hopper.setAutonomousCollectionRequested(true);
    hopper.periodic();
    assertEquals(12.55, deploy.lastLengthInches, 1e-9);
    assertEquals(0, hopper.intakeReachExtraInches());
    hopper.requestIntakeReach(true, true, true);
    hopper.setWantsSafeStow(true);
    assertEquals(0, hopper.intakeReachExtraInches());
  }

  @Test
  void collectionRecoveryIsExcludedDuringHomingAndCombinedScoreOrFeed() {
    hopper.setDriverWantsIntake(true);
    deploy.homed = false;
    hopper.periodic();
    assertEquals("intake-forward", intake.request, "homing cannot start an automatic reverse");
    deploy.homed = true;
    hopper.periodic();
    assertEquals("intake", intake.request, "normal collection can recover stalls after homing");
    assertEquals(12.55, deploy.lastLengthInches, 1e-9, "teleop OUT uses the shared wider collection goal");
    hopper.scoreRequest();
    assertEquals(HopperManagerState.SCORE_AND_INTAKE, hopper.getState());
    assertEquals("intake-forward", intake.request);
    hopper.periodic();
    assertEquals("intake-forward", intake.request, "active scoring must retain forward collection assist");
    hopper.feedRequest();
    assertEquals(HopperManagerState.FEED_AND_INTAKE, hopper.getState());
    assertEquals("intake-forward", intake.request);
    hopper.periodic();
    assertEquals("intake-forward", intake.request, "active shuttling cannot be automatically reversed");
  }

  @Test
  void autonomousOutStartsCollectionWithoutWaitingForIntakeMarkerOrEmptyHopper() throws Exception {
    full = true;
    mode(RobotMode.AUTONOMOUS, true);
    hopper.setAutonomousCollectionRequested(true);
    hopper.periodic();
    assertEquals(HopperManagerState.INTAKING, hopper.getState());
    assertEquals("intake", intake.request);
    assertEquals(12.55, deploy.lastLengthInches, 1e-9,
        "automatic OUT uses the same wider collection goal as teleop");
    assertEquals("idle", conveyor.request, "full protection still stops the floor");
    assertEquals("idle", feeder.request, "full protection still stops the feeder");
    int initialCalls = intake.collectionCalls;
    for (int i = 0; i < 110; i++) hopper.periodic();
    assertEquals(initialCalls + 110, intake.collectionCalls,
        "full occupancy must not stop per-loop collection updates used by the timed boost");
    full = false;
    hopper.periodic();
    assertEquals("assist", conveyor.request);
    assertEquals("reverse", feeder.request);
    hopper.setAutonomousCollectionRequested(false);
    hopper.periodic();
    assertEquals(HopperManagerState.IDLE_DEPLOYED, hopper.getState(), "action end must not restart OUT collection");
    assertEquals("idle", intake.request);
  }

  @Test
  void autonomousOutDoesNotOverrideExplicitStowSafeStowEjectOrShooting() throws Exception {
    mode(RobotMode.AUTONOMOUS, true);
    hopper.setAutonomousCollectionRequested(true);
    hopper.setOperatorWantsStow(true);
    hopper.periodic();
    assertEquals(HopperManagerState.IDLE_STOWED, hopper.getState());
    assertEquals(7.0, deploy.lastLengthInches, 1e-9,
        "automatic ramp tuck keeps the existing compression floor");
    assertEquals("retract", intake.request, "only the existing bounded retraction assist runs");
    hopper.setOperatorWantsStow(false);
    hopper.setWantsSafeStow(true);
    hopper.idleRequest();
    hopper.periodic();
    assertEquals(HopperManagerState.IDLE_SAFE_KICKER_STOW, hopper.getState());
    assertEquals("idle", intake.request);
    hopper.setWantsSafeStow(false);
    hopper.setDriverWantsEject(true);
    hopper.idleRequest();
    hopper.periodic();
    assertEquals(HopperManagerState.EJECTING, hopper.getState());
    assertEquals("eject", intake.request);
    hopper.setDriverWantsEject(false);
    hopper.scoreRequest();
    hopper.periodic();
    assertEquals(HopperManagerState.SCORE, hopper.getState());
    hopper.prepareScoreRequest();
    hopper.periodic();
    assertEquals(HopperManagerState.PREPARE_SCORE, hopper.getState(),
        "a shot readiness pause outranks implicit OUT collection without restarting its sweep");
    assertEquals("idle", intake.request);
    hopper.feedRequest();
    hopper.periodic();
    assertEquals(HopperManagerState.FEED, hopper.getState());
  }

  @Test
  void disabledAutoAndReleasedTeleopNeverBorrowAutomaticCollection() throws Exception {
    hopper.setAutonomousCollectionRequested(true);
    mode(RobotMode.AUTONOMOUS, false);
    hopper.periodic();
    assertEquals(HopperManagerState.IDLE_DEPLOYED, hopper.getState());
    assertEquals("idle", intake.request);
    mode(RobotMode.AUTONOMOUS, true);
    hopper.periodic();
    assertEquals("intake", intake.request);
    mode(RobotMode.TELEOPERATED, true);
    hopper.periodic();
    assertEquals(HopperManagerState.IDLE_DEPLOYED, hopper.getState());
    assertEquals("idle", intake.request, "released teleop remains held-only");
  }

  @Test
  void fuelAboardKeepsTheFloorClearingWithoutFeedingAnIdleShooter() {
    hopper.setDriverWantsIntake(true);
    for (int i = 0; i < 5; i++) {
      hopper.periodic();
      assertEquals(HopperManagerState.INTAKING, hopper.getState());
      assertEquals("assist", conveyor.request, "bulk occupancy must not stop the hopper floor");
      assertEquals("reverse", feeder.request, "intake assist must not feed Fuel into the idle shooter");
    }
  }

  @Test
  void fillingTheHopperStopsAssistAndClearingFullResumesIt() {
    hopper.setDriverWantsIntake(true);
    hopper.periodic();
    full = true;
    hopper.periodic();
    assertEquals("idle", conveyor.request);
    assertEquals("idle", feeder.request);
    full = false;
    hopper.periodic();
    assertEquals("assist", conveyor.request);
    assertEquals("reverse", feeder.request);
  }

  @Test
  void loadedStowedIntakeDoesNotRunTransport() {
    deploy.stowed = true;
    hopper.setDriverWantsIntake(true);
    hopper.periodic();
    assertEquals("idle", conveyor.request);
    assertEquals("idle", feeder.request);
  }

  private void clearOccupancyDebounce() throws InterruptedException {
    occupied = false;
    hopper.periodic();
    Thread.sleep(300); // Exercise the existing 0.25-second falling debounce with a genuinely false input.
    hopper.periodic();
    assertFalse(NetworkTableInstance.getDefault()
        .getEntry("/Catalyst/HopperManager/TowerSensorDebounced").getBoolean(true));
  }

  @Test
  void fullHopperWithFalseOccupancyCannotStageFuelIntoTheIdleShooter() throws InterruptedException {
    clearOccupancyDebounce();
    full = true;
    hopper.setDriverWantsIntake(true);
    hopper.periodic();
    assertEquals("idle", conveyor.request, "full must protect every branch, even inconsistent sensor inputs");
    assertEquals("idle", feeder.request, "full cannot select forward staging when occupancy reads false");
  }

  @Test
  void stowedIntakeWithFalseOccupancyCannotRunFloorAssist() throws InterruptedException {
    clearOccupancyDebounce();
    deploy.stowed = true;
    hopper.setDriverWantsIntake(true);
    hopper.periodic();
    assertEquals("idle", conveyor.request);
    assertEquals("idle", feeder.request);
  }

  @Test
  void releasingIntakeStopsLoadedFloorAndFeeder() {
    hopper.setDriverWantsIntake(true);
    hopper.periodic();
    hopper.setDriverWantsIntake(false);
    hopper.periodic();
    assertEquals(HopperManagerState.IDLE_DEPLOYED, hopper.getState());
    assertEquals("idle", conveyor.request);
    assertEquals("idle", feeder.request);
  }

  @Test
  void autonomousCollectionPrespinBlocksForwardStagingButLeavesFloorAndNormalTeleopIntake() throws Exception {
    mode(RobotMode.AUTONOMOUS, true);
    clearOccupancyDebounce();
    hopper.setDriverWantsIntake(true);
    hopper.periodic();
    Thread.sleep(550); // Establish the real collection timer that otherwise permits forward staging.
    hopper.periodic();
    assertEquals("stage", feeder.request, "prove the unguarded staging branch is actually reached");
    hopper.setCollectionPrespin(() -> true);
    hopper.periodic();
    assertEquals(HopperManagerState.INTAKING, hopper.getState());
    assertEquals("assist", conveyor.request);
    assertEquals("reverse", feeder.request);
    assertEquals("intake", intake.request);
    hopper.setDriverWantsIntake(false);
    full = true; // Idle's separate filling caller must also respect a still-spinning drum.
    hopper.periodic();
    assertEquals(HopperManagerState.IDLE_DEPLOYED, hopper.getState());
    assertEquals("idle", feeder.request);
    full = false;
    hopper.setDriverWantsIntake(true);
    hopper.periodic();
    Thread.sleep(550);
    mode(RobotMode.TELEOPERATED, true);
    hopper.periodic();
    assertEquals("stage", feeder.request, "autonomous prespin guard does not rewrite teleop collection");
  }

  @Test
  void collectionPrespinKeepsFullAndStowedProtectionAndDoesNotBlockActualScoring() throws Exception {
    mode(RobotMode.AUTONOMOUS, true);
    hopper.setCollectionPrespin(() -> true);
    hopper.setDriverWantsIntake(true);
    full = true;
    hopper.periodic();
    assertEquals("idle", conveyor.request);
    assertEquals("idle", feeder.request);
    full = false;
    deploy.stowed = true;
    hopper.periodic();
    assertEquals("idle", feeder.request);
    deploy.stowed = false;
    hopper.setDriverWantsIntake(false);
    hopper.scoreRequest(false);
    hopper.periodic();
    assertEquals(HopperManagerState.SCORE, hopper.getState());
    assertEquals("shoot", feeder.request, "readiness-approved SCORE owns feeding despite the prespin supplier");
  }
}
