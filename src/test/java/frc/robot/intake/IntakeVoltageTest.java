package frc.robot.intake;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.controls.NeutralOut;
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

  @BeforeAll
  static void setUp() {
    assertTrue(HAL.initialize());
    intake = new Intake(() -> now, () -> enabled);
  }

  @BeforeEach
  void resetCollection() {
    now = 0;
    enabled = true;
    intake.idle();
    NetworkTableInstance.getDefault().getEntry(Intake.COLLECTION_VOLTS_KEY).setDouble(8);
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
    assertEquals(9, requestedVolts(), 1e-9);
  }

  @Test
  void actualOutputsResetBoostOnEveryNonCollectionCommandAndDisabledCycle() {
    for (Runnable interruption : new Runnable[] {intake::idle, intake::eject,
        intake::shoot, intake::retractAssist}) {
      sustainCollection();
      interruption.run();
      now += .02;
      intake.intake();
      assertEquals(8, requestedVolts(), 1e-9, "the next collection starts from its baseline");
    }
    sustainCollection();
    enabled = false;
    now += .02;
    intake.intake();
    assertInstanceOf(NeutralOut.class, intake.getMechanism().getMotor().getTalonFX().getAppliedControl());
    enabled = true;
    now += .02;
    intake.intake();
    assertEquals(8, requestedVolts(), 1e-9, "disabled time cannot prime collection boost");
  }

  @Test
  void collectionReadsLiveVoltageWithFiniteBoundsAndSafeFallback() {
    var setting = NetworkTableInstance.getDefault().getEntry(Intake.COLLECTION_VOLTS_KEY);
    assertEquals(8.0, setting.getDouble(-1.0));
    for (double[] sample : new double[][] {
        {6.5, 6.5}, {9.0, 9.0}, {20.0, 10.0}, {-2.0, 4.0},
        {Double.NaN, 8.0}, {Double.POSITIVE_INFINITY, 8.0}}) {
      setting.setDouble(sample[0]);
      intake.intake();
      assertEquals(sample[1], requestedVolts(), 1e-9);
    }
    setting.setDouble(10.0);
    intake.shoot();
    assertEquals(3.25, requestedVolts(), 1e-9);
    intake.retractAssist();
    assertEquals(2.75, requestedVolts(), 1e-9);
    assertEquals(75.0, intake.getMechanism().getMotor().getStatorCurrentLimit(), 1e-9);
  }
}
