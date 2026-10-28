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
      assertEquals(12.0, assertInstanceOf(VoltageOut.class, floorMotor.getAppliedControl()).Output, 1e-9);
      assertEquals(12.0, assertInstanceOf(VoltageOut.class, feederMotor.getAppliedControl()).Output, 1e-9);
      floor.initialShot();
      assertEquals(12.0, assertInstanceOf(VoltageOut.class, floorMotor.getAppliedControl()).Output, 1e-9);
      var nt = org.wpilib.networktables.NetworkTableInstance.getDefault();
      nt.getEntry(Conveyor.SHOOT_VOLTS_KEY).setDouble(9.4);
      nt.getEntry(Feeder.SHOOT_VOLTS_KEY).setDouble(10.2);
      floor.shoot(); indexer.shoot();
      assertEquals(9.4, assertInstanceOf(VoltageOut.class, floorMotor.getAppliedControl()).Output, 1e-9);
      assertEquals(10.2, assertInstanceOf(VoltageOut.class, feederMotor.getAppliedControl()).Output, 1e-9);
      nt.getEntry(Conveyor.SHOOT_VOLTS_KEY).setDouble(50);
      nt.getEntry(Feeder.SHOOT_VOLTS_KEY).setDouble(-50);
      floor.initialShot(); indexer.shoot();
      assertEquals(12.0, assertInstanceOf(VoltageOut.class, floorMotor.getAppliedControl()).Output, 1e-9);
      assertEquals(8.0, assertInstanceOf(VoltageOut.class, feederMotor.getAppliedControl()).Output, 1e-9);
      nt.getEntry(Conveyor.SHOOT_VOLTS_KEY).setDouble(Double.NaN);
      nt.getEntry(Feeder.SHOOT_VOLTS_KEY).setDouble(Double.POSITIVE_INFINITY);
      floor.shoot(); indexer.shoot();
      assertEquals(12.0, assertInstanceOf(VoltageOut.class, floorMotor.getAppliedControl()).Output, 1e-9);
      assertEquals(12.0, assertInstanceOf(VoltageOut.class, feederMotor.getAppliedControl()).Output, 1e-9);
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
