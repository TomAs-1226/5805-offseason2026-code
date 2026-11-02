package frc.robot.deploy;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;

/** Native cache freshness/calibration checks, not proof of physical carriage motion. */
class DeployPositionFeedbackNativeTest {
  @Test void pairedNativePositionEvidenceNeedsAHomedCalibratedMechanism() throws Exception {
    assertTrue(HAL.initialize());
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    Thread.sleep(100);
    var deploy = new Deploy(Deploy.NOMINAL_TRAVEL_MOTOR_ROTATIONS, true);
    try {
      assertFalse(deploy.getPositionFeedback().trusted());
      deploy.markStowedHere();
      assertTrue(deploy.hasHomed());
      Deploy.PositionFeedback feedback = deploy.getPositionFeedback();
      for (int i = 0; i < 30 && !feedback.trusted(); i++) {
        deploy.periodic();
        Thread.sleep(20);
        feedback = deploy.getPositionFeedback();
      }
      assertTrue(feedback.trusted(), "fresh cached status/position/current for both calibrated sides");
      assertTrue(Double.isFinite(feedback.leaderInches()));
      assertTrue(Double.isFinite(feedback.followerInches()));
      assertEquals(feedback.leaderInches(), feedback.followerInches(), .10);
    } finally {
      deploy.idle();
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      HAL.shutdown();
    }
  }
}
