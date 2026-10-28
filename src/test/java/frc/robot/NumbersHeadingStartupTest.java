package frc.robot;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;

/** Real Phoenix composition: alliance changes must not rotate an existing arbitrary field frame. */
class NumbersHeadingStartupTest {
  @Test void retainedNativeYawIsNotRotatedAtFirstRedStartupOrSubsequentAllianceChanges() throws Exception {
    assertTrue(HAL.initialize());
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(false);
    DriverStationSim.setAllianceStationId(AllianceStationID.RED_1);
    DriverStationSim.notifyNewData(); Thread.sleep(100);
    Numbers robot = new Numbers();
    try {
      double heading = Math.toRadians(73);
      robot.drive.resetPose(new Pose2d(3, 3, Rotation2d.fromRadians(heading)));
      for (AllianceStationID station : new AllianceStationID[] {
          AllianceStationID.RED_1, AllianceStationID.BLUE_1, AllianceStationID.RED_1}) {
        DriverStationSim.setAllianceStationId(station);
        DriverStationSim.notifyNewData(); Thread.sleep(40);
        robot.periodic();
        assertEquals(heading, robot.drive.getPose().getRotation().getRadians(), .02,
            "changing alliance is operator perspective, not a native field heading reset");
      }
    } finally {
      robot.drive.disableInternalSim(); robot.drivetrain.close(); HAL.shutdown();
    }
  }
}
