package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.signals.NeutralModeValue;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;

/** Verify native drive configuration, including returning from a deliberate calibration coast. */
class WheelNeutralSimTest {
  @Test void disabledBrakesAllModulesExceptAnExplicitCalibrationHold() throws Exception {
    assertTrue(HAL.initialize());
    try {
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      Thread.sleep(100);
      assertTrue(RobotState.isDisabled(), "fixture must establish disabled before testing calibration hold");
      try (var drivetrain = NumbersDrivetrain.createDrivetrain()) {
        for (int i = 0; i < 4; i++) {
          drivetrain.getModule(i).getDriveMotor().getSimState().setSupplyVoltage(12);
          drivetrain.getModule(i).getSteerMotor().getSimState().setSupplyVoltage(12);
        }
        Thread.sleep(100);
        var setup = new WheelSetup(drivetrain);
        for (boolean held : new boolean[] {false, true, false}) {
          setup.holdForMode(held);
          setup.periodic();
          NeutralModeValue expected = held ? NeutralModeValue.Coast : NeutralModeValue.Brake;
          // WheelSetup writes on a worker. Do not flood that worker's bus with configuration reads
          // while it is still applying the change; await its native result before reading it back.
          var nt = NetworkTableInstance.getDefault();
          var applied = nt.getEntry("/Catalyst/Numbers/Setup/NeutralModeApplied");
          var error = nt.getEntry("/Catalyst/Numbers/Setup/NeutralModeError");
          long deadline = System.nanoTime() + 3_000_000_000L;
          while ((!expected.name().equals(applied.getString("")) || !error.getString("pending").isEmpty())
              && System.nanoTime() < deadline) {
            Thread.sleep(20);
          }
          assertEquals(expected.name(), applied.getString(""),
              "native neutral write did not complete: " + error.getString("missing result"));
          assertEquals("", error.getString("missing result"));
          for (int i = 0; i < 4; i++) {
            var module = drivetrain.getModule(i);
            MotorOutputConfigs output = new MotorOutputConfigs();
            var status = module.getDriveMotor().getConfigurator().refresh(output, .1);
            assertTrue(status.isOK(), "module " + i + " config read failed: " + status.getName());
            assertEquals(expected, output.NeutralMode, "module " + i + " native drive neutral mode");
          }
        }
      }
    } finally { HAL.shutdown(); }
  }
}
