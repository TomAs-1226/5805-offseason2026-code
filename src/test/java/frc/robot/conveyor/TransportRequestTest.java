package frc.robot.conveyor;

import static org.junit.jupiter.api.Assertions.*;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import frc.robot.feeder.Feeder;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

/** Actual native outputs preserve staging and neutral while increasing only scoring transport. */
class TransportRequestTest {
  @Test void scoringOutputDoesNotLeakIntoStagingOrIdle() {
    assertTrue(HAL.initialize());
    Conveyor floor = new Conveyor();
    Feeder indexer = new Feeder();
    var floorMotor = floor.getMechanism().getMotor().getTalonFX();
    var feederMotor = indexer.getMechanism().getMotor().getTalonFX();
    try {
      floor.shoot(); indexer.shoot();
      assertEquals(10.5, assertInstanceOf(VoltageOut.class, floorMotor.getAppliedControl()).Output, 1e-9);
      assertEquals(10.5, assertInstanceOf(VoltageOut.class, feederMotor.getAppliedControl()).Output, 1e-9);
      floor.initialShot();
      assertEquals(10.5, assertInstanceOf(VoltageOut.class, floorMotor.getAppliedControl()).Output, 1e-9);
      floor.ballFilling(); indexer.ballFilling();
      assertEquals(1.0, assertInstanceOf(VoltageOut.class, floorMotor.getAppliedControl()).Output, 1e-9);
      assertEquals(1.5, assertInstanceOf(VoltageOut.class, feederMotor.getAppliedControl()).Output, 1e-9);
      floor.intakeAssist(); indexer.intaking();
      assertEquals(2.0, assertInstanceOf(VoltageOut.class, floorMotor.getAppliedControl()).Output, 1e-9);
      assertEquals(-1.5, assertInstanceOf(VoltageOut.class, feederMotor.getAppliedControl()).Output, 1e-9);
      floor.idle(); indexer.idle();
      assertInstanceOf(NeutralOut.class, floorMotor.getAppliedControl());
      assertInstanceOf(NeutralOut.class, feederMotor.getAppliedControl());
    } finally { floor.idle(); indexer.idle(); }
  }
}
