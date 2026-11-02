package frc.robot.intake;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.signals.InvertedValue;
import frc.robot.Constants;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.networktables.NetworkTableInstance;

/** Inspect the actual motor request: a collection edit must not change shooting or retract assist. */
class IntakeVoltageTest {
  private static Intake intake;
  private static double now;
  private static boolean enabled;
  private static Intake.MotorLoad load;

  @BeforeAll
  static void setUp() {
    assertTrue(HAL.initialize());
    load = new Intake.MotorLoad(70, 12, true);
    intake = new Intake(() -> now, () -> enabled, () -> load);
  }

  @BeforeEach
  void resetCollection() {
    now = 0;
    enabled = true;
    load = new Intake.MotorLoad(70, 12, true);
    intake.idle();
    intake.setDriverBoost(false);
    NetworkTableInstance.getDefault().getEntry(Intake.COLLECTION_VOLTS_KEY).setDouble(7.2);
  }

  @Test void heldDriverBoostRaisesCollectionButCannotOverrideJamClearOrShotOutputs() {
    intake.intake();
    assertEquals(7.2 * Intake.COLLECTION_OUTPUT_SCALE, requestedVolts(), 1e-9);
    intake.setDriverBoost(true);
    intake.intake();
    assertEquals(8.2 * Intake.COLLECTION_OUTPUT_SCALE, requestedVolts(), 1e-9);
    for (int i = 0; i < 110; i++) { now += .02; intake.intake(); }
    assertEquals(9.0 * Intake.COLLECTION_OUTPUT_SCALE, requestedVolts(), 1e-9);
    intake.intakeWithoutJamRecovery();
    assertEquals(8.1 * Intake.COLLECTION_OUTPUT_SCALE, requestedVolts(), 1e-9,
        "shot collection keeps only its established sustained boost");
    intake.idle();
    requestConfirmedJam();
    now = .67; intake.intake();
    assertEquals(-4, requestedVolts(), 1e-9, "RB never overrules a measured stall reversal");
    intake.shoot(); assertEquals(3.25, requestedVolts(), 1e-9);
    intake.retractAssist(); assertEquals(2.75, requestedVolts(), 1e-9);
    intake.setDriverBoost(false); intake.idle(); intake.intake();
    assertEquals(7.2 * Intake.COLLECTION_OUTPUT_SCALE, requestedVolts(), 1e-9);
  }

  private double requestedVolts() {
    return assertInstanceOf(VoltageOut.class,
        intake.getMechanism().getMotor().getTalonFX().getAppliedControl()).Output;
  }

  private void sustainCollection() {
    for (int i = 0; i <= 101; i++) {
      now += .02;
      intake.intake();
    }
    assertEquals(8.1 * Intake.COLLECTION_OUTPUT_SCALE, requestedVolts(), 1e-9);
  }

  private void requestConfirmedJam() {
    intake.idle();
    load = new Intake.MotorLoad(70, 12, true);
    for (int i = 0; i <= 15; i++) {
      now = i * .02;
      intake.intake();
    }
    load = new Intake.MotorLoad(0, 70, true);
    for (int i = 16; i <= 27; i++) {
      now = i * .02;
      intake.intake();
    }
    assertInstanceOf(NeutralOut.class, intake.getMechanism().getMotor().getTalonFX().getAppliedControl());
  }

  @Test
  void automaticClearingUsesRealNeutralAndReverseRequestsOnThePairedLeader() {
    requestConfirmedJam();
    now = .67;
    intake.intake();
    assertEquals(-4, requestedVolts(), 1e-9);
    assertPairedFollower();
    now = .88;
    intake.intake();
    assertInstanceOf(NeutralOut.class, intake.getMechanism().getMotor().getTalonFX().getAppliedControl());
    now = .98;
    intake.intake();
    assertEquals(7.2 * Intake.COLLECTION_OUTPUT_SCALE, requestedVolts(), 1e-9, "clearing restarts forward at baseline, not the boost");
    assertPairedFollower();
    assertEquals(60, intake.getMechanism().getMotor().getStatorCurrentLimit());
  }

  @Test
  void anEnabledPausedManagerCannotLeaveTheClearingPulseRunning() {
    requestConfirmedJam();
    now = .67;
    intake.intake();
    assertEquals(-4, requestedVolts(), 1e-9);
    now = .80;
    intake.periodic(); // No manager update: the independent robot loop still ticks Intake.
    assertEquals(-4, requestedVolts(), 1e-9);
    now = .88;
    intake.periodic();
    assertInstanceOf(NeutralOut.class, intake.getMechanism().getMotor().getTalonFX().getAppliedControl());
    assertPairedFollower();
    intake.intake();
    assertInstanceOf(NeutralOut.class, intake.getMechanism().getMotor().getTalonFX().getAppliedControl());
    now = .98;
    intake.intake();
    assertEquals(7.2 * Intake.COLLECTION_OUTPUT_SCALE, requestedVolts(), 1e-9);
  }

  @Test
  void disabledOrStaleObservationsCannotRetainAReverseRequest() {
    requestConfirmedJam();
    now = .67;
    intake.intake();
    assertEquals(-4, requestedVolts(), 1e-9);
    load = new Intake.MotorLoad(0, 70, false);
    now = .69;
    intake.intake();
    assertInstanceOf(NeutralOut.class, intake.getMechanism().getMotor().getTalonFX().getAppliedControl());
    requestConfirmedJam();
    now = .67;
    intake.intake();
    enabled = false;
    intake.periodic(); // Managers may be paused, so no idle() call can be assumed.
    assertInstanceOf(NeutralOut.class, intake.getMechanism().getMotor().getTalonFX().getAppliedControl());
    assertPairedFollower();
    enabled = true;
    now = .69;
    intake.intake();
    assertEquals(7.2 * Intake.COLLECTION_OUTPUT_SCALE, requestedVolts(), 1e-9);
  }

  @Test
  void activeShotCollectionCancelsRecoveryAndRetainsForwardVoltage() {
    requestConfirmedJam();
    now = .67;
    intake.intake();
    assertEquals(-4, requestedVolts(), 1e-9);
    now = .69;
    intake.intakeWithoutJamRecovery();
    assertEquals(7.2 * Intake.COLLECTION_OUTPUT_SCALE, requestedVolts(), 1e-9);
    for (int i = 35; i <= 70; i++) {
      now = i * .02;
      intake.intakeWithoutJamRecovery();
      assertEquals(7.2 * Intake.COLLECTION_OUTPUT_SCALE, requestedVolts(), 1e-9, "a loaded stalled motor cannot reverse while feeding");
    }
    intake.shoot();
    assertEquals(3.25, requestedVolts(), 1e-9);
    intake.retractAssist();
    assertEquals(2.75, requestedVolts(), 1e-9);
  }

  private static void assertPairedFollower() {
    var follower = assertInstanceOf(Follower.class,
        intake.getMechanism().getMotor().getFollowerTalonFX().getAppliedControl());
    assertEquals(50, follower.LeaderID);
    assertEquals(MotorAlignmentValue.Opposed, follower.MotorAlignment);
  }

  @Test
  void repairedPairUsesOriginalLeaderAndOpposedFollowerWithNativeCurrentLimits() {
    assertTrue(!Intake.RIGHT_ONLY);
    var motor = intake.getMechanism().getMotor();
    assertEquals(Constants.Mechanisms.INTAKE_LEFT, motor.getTalonFX().getDeviceID());
    assertEquals(50, motor.getTalonFX().getDeviceID());
    assertEquals(1, motor.getFollowerCount());
    assertEquals(null, intake.isolatedLeftMotor());
    var right = motor.getFollowerTalonFX();
    assertEquals(31, right.getDeviceID());
    assertPairedFollower();
    var output = new MotorOutputConfigs();
    assertTrue(motor.getTalonFX().getConfigurator().refresh(output).isOK());
    assertEquals(InvertedValue.CounterClockwise_Positive, output.Inverted);
    assertEquals(NeutralModeValue.Coast, output.NeutralMode);
    assertTrue(right.getConfigurator().refresh(output).isOK());
    assertEquals(NeutralModeValue.Coast, output.NeutralMode);
    for (var talon : new com.ctre.phoenix6.hardware.TalonFX[] {motor.getTalonFX(), right}) {
      var limits = new CurrentLimitsConfigs();
      assertTrue(talon.getConfigurator().refresh(limits).isOK());
      assertTrue(limits.StatorCurrentLimitEnable);
      assertEquals(60, limits.StatorCurrentLimit, 1e-9);
    }
    motor.setSupplyCurrentLimit(50);
    assertEquals(50, motor.getSupplyCurrentLimit());
    assertEquals(60, motor.getStatorCurrentLimit());
    intake.intake();
    assertEquals(6.912, requestedVolts(), 1e-9, "saved 7.2 V request gets exactly one 4% reduction");
    assertPairedFollower();
    intake.eject();
    assertEquals(-6, requestedVolts(), 1e-9);
    assertPairedFollower();
    enabled = false;
    intake.periodic();
    assertInstanceOf(NeutralOut.class, motor.getTalonFX().getAppliedControl());
    assertPairedFollower(); // Follower follows the neutral leader; it does not become a VoltageOut.
  }

  @Test
  void actualOutputsResetBoostOnEveryNonCollectionCommandAndDisabledCycle() {
    for (Runnable interruption : new Runnable[] {intake::idle, intake::eject,
        intake::shoot, intake::retractAssist}) {
      sustainCollection();
      interruption.run();
      now += .02;
      intake.intake();
      assertEquals(7.2 * Intake.COLLECTION_OUTPUT_SCALE, requestedVolts(), 1e-9, "the next collection starts from its baseline");
    }
    sustainCollection();
    enabled = false;
    now += .02;
    intake.intake();
    assertInstanceOf(NeutralOut.class, intake.getMechanism().getMotor().getTalonFX().getAppliedControl());
    enabled = true;
    load = new Intake.MotorLoad(70, 12, true);
    now += .02;
    intake.intake();
    assertEquals(7.2 * Intake.COLLECTION_OUTPUT_SCALE, requestedVolts(), 1e-9, "disabled time cannot prime collection boost");
  }

  @Test
  void collectionReadsLiveVoltageWithFiniteBoundsAndSafeFallback() {
    var setting = NetworkTableInstance.getDefault().getEntry(Intake.COLLECTION_VOLTS_KEY);
    assertEquals(7.2, setting.getDouble(-1.0));
    for (double[] sample : new double[][] {
        {6.5, 6.5}, {9.0, 9.0}, {20.0, 9.0}, {-2.0, 3.6},
        {Double.NaN, 7.2}, {Double.POSITIVE_INFINITY, 7.2}}) {
      setting.setDouble(sample[0]);
      intake.intake();
      assertEquals(sample[1] * Intake.COLLECTION_OUTPUT_SCALE, requestedVolts(), 1e-9);
    }
    setting.setDouble(10.0);
    intake.shoot();
    assertEquals(3.25, requestedVolts(), 1e-9);
    intake.retractAssist();
    assertEquals(2.75, requestedVolts(), 1e-9);
    assertEquals(60.0, intake.getMechanism().getMotor().getStatorCurrentLimit(), 1e-9);
  }
}
