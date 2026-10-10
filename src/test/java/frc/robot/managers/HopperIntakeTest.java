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
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.networktables.NetworkTableInstance;

/** Bulk hopper occupancy must not masquerade as a staged ball and stop intake transport. */
class HopperIntakeTest {
  private static RecordingDeploy deploy;
  private static RecordingConveyor conveyor;
  private static RecordingFeeder feeder;
  private static HopperManager hopper;
  private static boolean full;
  private static boolean occupied;

  private static class RecordingDeploy extends Deploy {
    boolean stowed;
    @Override public boolean isFullyStowed() { return stowed; }
    @Override public void setLengthInches(double inches) {}
    @Override public void periodic() {}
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
    hopper = new HopperManager(deploy, new Intake(), conveyor, feeder,
        () -> full, () -> occupied, () -> 0.0);
  }

  @BeforeEach
  void reset() {
    full = false;
    occupied = true;
    deploy.stowed = false;
    hopper.setDriverWantsIntake(false);
    hopper.setDriverWantsEject(false);
    hopper.setOperatorWantsStow(false);
    hopper.idleRequest();
    hopper.periodic();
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
}
