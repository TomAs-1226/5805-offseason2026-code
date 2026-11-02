package frc.robot;

import static org.junit.jupiter.api.Assertions.*;
import frc.robot.conveyor.Conveyor;
import frc.robot.deploy.Deploy;
import frc.robot.feeder.Feeder;
import frc.robot.hood.Hood;
import frc.robot.hub.HubActivity;
import frc.robot.intake.Intake;
import frc.robot.managers.HopperManager;
import frc.robot.managers.RobotManager;
import frc.robot.shooter.Shooter;
import frc.robot.shooter.ShooterConfig;
import frc.robot.shooter.ShooterGainTuning;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.driverstation.RobotState;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;

/** Native Phoenix write acknowledgement and real manager/hood targets, beyond manifest checks. */
class ShotTuningSimTest {
  private void enable(boolean enabled) throws Exception {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
    Thread.sleep(100);
    assertEquals(enabled, RobotState.isEnabled());
  }

  @Test void actualGainAcceptanceWaitsForDisableAndShotOffsetsReachClampedTargets() throws Exception {
    assertTrue(HAL.initialize());
    try {
      enable(false);
      var nt = NetworkTableInstance.getDefault();
      nt.getEntry(ShooterGainTuning.KP_KEY).setDouble(ShooterConfig.KP);
      nt.getEntry(ShooterGainTuning.KS_KEY).setDouble(ShooterConfig.KS);
      nt.getEntry(ShooterGainTuning.KV_KEY).setDouble(ShooterConfig.KV);
      assertEquals(1555.0 / 1560.0, ShooterConfig.DEFAULT_SCORE_RPM_TRIM, 1e-12,
          "the independent scoring trim lowers the 1560 RPM reference by five RPM");
      nt.getEntry(ShooterConfig.SCORE_RPM_TRIM_KEY).setDouble(1555.0 / 1560.0);
      nt.getEntry(ShooterConfig.NEAR_RPM_TRIM_KEY).setDouble(1.0);
      nt.getEntry(ShooterConfig.FAR_RPM_TRIM_KEY).setDouble(1.0);
      nt.getEntry(ShooterConfig.MANUAL_SCORE_RPM_KEY).setDouble(0.0);
      var shooter = new Shooter();
      shooter.getMechanism().getPrimaryMotor().getTalonFX().getSimState().setSupplyVoltage(12.0);
      shooter.getMechanism().simulationPeriodic();
      Thread.sleep(100);
      enable(true);
      nt.getEntry(ShooterGainTuning.KP_KEY).setDouble(4.0);
      for (int i=0; i<20; i++) { shooter.updateTuning(); Thread.sleep(20); }
      assertEquals(0.0, nt.getEntry("/Catalyst/Numbers/Shooter/Gains/Attempts").getDouble(-1),
          "enabled edits must not submit a configuration write");
      assertTrue(nt.getEntry("/Catalyst/Numbers/Shooter/Gains/Pending").getBoolean(false));
      enable(false);
      for (int i=0; i<100; i++) {
        shooter.updateTuning();
        if (!nt.getEntry("/Catalyst/Numbers/Shooter/Gains/Pending").getBoolean(true)) break;
        Thread.sleep(20);
      }
      assertFalse(nt.getEntry("/Catalyst/Numbers/Shooter/Gains/Pending").getBoolean(true));
      assertEquals("", nt.getEntry("/Catalyst/Numbers/Shooter/Gains/Error").getString("missing"));
      assertTrue(nt.getEntry("/Catalyst/Numbers/Shooter/Gains/AppliedKnown").getBoolean(false));
      assertEquals(4.0, nt.getEntry("/Catalyst/Numbers/Shooter/Gains/AppliedKp").getDouble(0));

      Hood hood = new Hood();
      hood.markDownHere();
      assertTrue(hood.hasHomed());
      HopperManager hopper = new HopperManager(new Deploy(), new Intake(), new Conveyor(),
          new Feeder(), () -> false, () -> false);
      RobotManager manager = new RobotManager(hopper, hood, shooter, new HubActivity());
      enable(true);
      nt.getEntry(ShooterConfig.RPM_TRIM_KEY).setDouble(1.2);
      nt.getEntry(ShooterConfig.HOOD_OFFSET_KEY).setDouble(2.5);
      manager.setScoringDistanceMeters(2.38); // Measured table sample: hood20deg.
      manager.holdScore(true); // Normal range tuning; force now deliberately uses the fixed close preset.
      manager.periodic();
      assertEquals(22.5, nt.getEntry("/Catalyst/Hood/GoalAngle").getDouble(0), 1e-6);
      double expectedTrimmedRpm = ShooterConfig.DISTANCE_TO_SCORE_RPM.get(2.38)
          * 1.2 * (1555.0 / 1560.0) + ShooterConfig.DEFAULT_SCORE_RPM_OFFSET;
      assertEquals(expectedTrimmedRpm,
          nt.getEntry("/Catalyst/RobotManager/CommandedRpm").getDouble(0), 1e-6);
      nt.getEntry(ShooterConfig.MANUAL_SCORE_RPM_KEY).setDouble(1425.0);
      manager.periodic();
      assertEquals(1425.0, nt.getEntry("/Catalyst/RobotManager/CommandedRpm").getDouble(0), 1e-6,
          "manual target is RPM, applied once without the saved multiplier");
      assertEquals(22.5, nt.getEntry("/Catalyst/Hood/GoalAngle").getDouble(0), 1e-6,
          "RPM practice adjustment must not change the hood table or physical range");
      manager.holdScore(false);
      manager.periodic();
      assertEquals(ShooterConfig.IDLE_RPM,
          nt.getEntry("/Catalyst/RobotManager/CommandedRpm").getDouble(0), 1e-6,
          "manual override must never latch shooting after release");
      nt.getEntry(ShooterConfig.MANUAL_SCORE_RPM_KEY).setDouble(0.0);
      manager.holdScore(true);
      manager.periodic();
      assertEquals(expectedTrimmedRpm,
          nt.getEntry("/Catalyst/RobotManager/CommandedRpm").getDouble(0), 1e-6,
          "zero immediately restores the original table plus saved trims");
      nt.getEntry(ShooterConfig.HOOD_OFFSET_KEY).setDouble(-5.0);
      manager.setScoringDistanceMeters(1.42);
      manager.periodic();
      assertEquals(Hood.MIN_ANGLE_DEG, nt.getEntry("/Catalyst/Hood/GoalAngle").getDouble(0), 1e-6,
          "the offset must not defeat the physical lower stop");
      manager.holdScore(false);
      manager.periodic();
      assertEquals(Hood.MIN_ANGLE_DEG, nt.getEntry("/Catalyst/Hood/GoalAngle").getDouble(0), 1e-6,
          "idle never inherits a shot offset");
    } finally { HAL.shutdown(); }
  }
}
