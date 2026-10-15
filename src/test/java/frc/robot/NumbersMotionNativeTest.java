package frc.robot;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.command3.Scheduler;
import com.ctre.phoenix6.Utils;

class NumbersMotionNativeTest {
    @Test void realNativeFramesAtRestAndDuringManualDrivingRemainUsable() throws Exception {
        assertTrue(HAL.initialize());
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
        DriverStationSim.notifyNewData();
        Numbers robot = null;
        try {
            robot = new Numbers();
      org.junit.jupiter.api.Assertions.assertFalse(robot.physics.gyroWheelOdometryControlsMotion(),
          "unqualified changing-steering estimator stays diagnostic-only on Numbers");
            robot.drive.resetPose(new Pose2d(2, 4, Rotation2d.ZERO));
            robot.physics.seedMotionAtRest(new Pose2d(2, 4, Rotation2d.ZERO));
            Thread.sleep(100);
            for (int i = 0; i < 35; i++) {
                if (i >= 5) robot.drive.driveFieldAbsolute(1, 0, 0);
                robot.periodic();
                var frame = robot.drivetrain.getState();
                var motion = robot.physics.motion();
                System.out.printf("[motion native] i=%d valid=%s age=%.4f mode=%s err=%.4f fix=%s why=%s%n",
                        i, robot.drivetrain.isOdometryValid(), Utils.getCurrentTimeSeconds() - frame.Timestamp,
                        motion.mode(), motion.disagreementMps(), motion.requiresAbsoluteFix(), motion.reason());
                if (i >= 3) assertTrue(motion.usable(), motion.toString());
                Thread.sleep(20);
            }
        } finally {
            if (robot != null) robot.endTeleop();
            Scheduler.getDefault().cancelAll();
            DriverStationSim.setEnabled(false);
            DriverStationSim.notifyNewData();
            HAL.shutdown();
        }
    }
}
