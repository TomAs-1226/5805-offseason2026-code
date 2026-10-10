package frc.robot.intake;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.controls.VoltageOut;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.networktables.NetworkTableInstance;

/** Inspect the actual motor request: a collection edit must not change shooting or retract assist. */
class IntakeVoltageTest {
  private static Intake intake;

  @BeforeAll
  static void setUp() {
    assertTrue(HAL.initialize());
    intake = new Intake();
  }

  private double requestedVolts() {
    return assertInstanceOf(VoltageOut.class,
        intake.getMechanism().getMotor().getTalonFX().getAppliedControl()).Output;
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
