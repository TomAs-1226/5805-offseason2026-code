package frc.robot.deploy;

import static org.junit.jupiter.api.Assertions.*;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;

/** Accepted native requests, not a claim the instant-arrival plant models mechanical binding. */
class DeployRetractionRecoveryNativeTest {
  private static RetractionAdvisory.Side side(double t, double p) {
    return new RetractionAdvisory.Side(p, 49, t, true);
  }
  private static void assertPosition(Deploy deploy, double p) {
    var motors = deploy.getMechanism().getDifferentialMechanism();
    assertEquals(p, assertInstanceOf(PositionVoltage.class, motors.getLeader().getAppliedControl()).Position, 1e-9);
    assertEquals(p, assertInstanceOf(PositionVoltage.class, motors.getFollower().getAppliedControl()).Position, 1e-9);
  }

  @Test void repeatedManagerStowRequestsRetainSmallReleaseThenNeutralAndRetryBothNativeMotors() throws Exception {
    assertTrue(HAL.initialize());
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    Thread.sleep(100);
    Deploy deploy = new Deploy(Deploy.NOMINAL_TRAVEL_MOTOR_ROTATIONS, true);
    boolean[] fullStow = {true};
    deploy.setStowRecoveryAllowed(() -> fullStow[0]);
    try {
      deploy.markStowedHere();
      assertTrue(deploy.hasHomed());
      deploy.setLengthInches(7);
      for (int i = 0; i < 6; i++) {
        double t = i * .02;
        deploy.updateRetractionRecovery(t, false, side(t, 11), side(t, 11.05));
        // The two manager/Numbers ticks may see the same feedback frame and same original intent.
        deploy.setLengthInches(7);
        deploy.updateRetractionRecovery(t, false, side(t, 11), side(t, 11.05));
        deploy.setLengthInches(7);
        assertPosition(deploy, 11.15);
      }
      deploy.updateRetractionRecovery(.14, false, side(.14, 11), side(.14, 11.05));
      deploy.setLengthInches(7);
      var motors = deploy.getMechanism().getDifferentialMechanism();
      assertInstanceOf(NeutralOut.class, motors.getLeader().getAppliedControl());
      assertInstanceOf(NeutralOut.class, motors.getFollower().getAppliedControl());
      for (int i = 8; i <= 12; i++) {
        double t = i * .02;
        deploy.updateRetractionRecovery(t, false, side(t, 11), side(t, 11.05));
      }
      deploy.setLengthInches(7);
      assertPosition(deploy, 7);
      fullStow[0] = false; // Scoring compaction shares the goal, never the full-stow context.
      deploy.updateRetractionRecovery(.26, true, side(.26, 11), side(.26, 11.05));
      deploy.setLengthInches(7);
      assertPosition(deploy, 7);
      fullStow[0] = true;
      deploy.setLengthInchesMotionMagic(7);
      deploy.updateRetractionRecovery(.28, true, side(.28, 11), side(.28, 11.05));
      deploy.setLengthInchesMotionMagic(7);
      assertEquals(7, assertInstanceOf(MotionMagicVoltage.class, motors.getLeader().getAppliedControl()).Position, 1e-9);
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      Thread.sleep(100);
      deploy.setLengthInches(7);
      deploy.updateRetractionRecovery(.30, true, side(.30, 11), side(.30, 11.05));
      deploy.setLengthInches(7);
      assertPosition(deploy, 7); // Request routing remains ordinary, native DS inhibits disabled output.
    } finally {
      deploy.idle();
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
    }
  }
}
