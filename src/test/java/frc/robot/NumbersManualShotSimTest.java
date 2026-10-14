package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.managers.RobotManagerState;
import frc.robot.shooter.ShooterConfig;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;

/** The actual RT and yaw bindings must retain wheel spin, never borrow a simulated pose as a tag. */
class NumbersManualShotSimTest {
    private static void pad(double rt, double yaw) {
        int port = Constants.Controllers.DRIVER;
        DriverStationSim.setJoystickAxesMaximumIndex(port, 5);
        DriverStationSim.setJoystickAxesAvailable(port, 0b111111);
        for (int axis = 0; axis <= 5; axis++) DriverStationSim.setJoystickAxis(port, axis, 0);
        DriverStationSim.setJoystickAxis(port, 2, yaw);
        DriverStationSim.setJoystickAxis(port, 5, rt);
        DriverStationSim.notifyNewData();
    }

    private static void run(Numbers robot, int loops) throws InterruptedException {
        for (int i = 0; i < loops; i++) {
            robot.periodic();
            Thread.sleep(20);
        }
    }

    private static void assertNoShootingRequest(Numbers robot) {
        var state = robot.hopperManager.getState();
        assertNotEquals(frc.robot.managers.HopperManagerState.SCORE, state);
        assertNotEquals(frc.robot.managers.HopperManagerState.SCORE_AND_INTAKE, state);
        assertNotEquals(frc.robot.managers.HopperManagerState.FEED, state);
        assertNotEquals(frc.robot.managers.HopperManagerState.FEED_AND_INTAKE, state);
    }

    @Test void realRtYawOverrideRetainsWheelCommandAndFreshSimOdometryCannotUnlockFeed() throws Exception {
        assertTrue(HAL.initialize());
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setAllianceStationId(org.wpilib.hardware.hal.AllianceStationID.BLUE_1);
        DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
        DriverStationSim.setEnabled(true);
        pad(0, 0);
        Thread.sleep(100);
        Numbers robot = null;
        var nt = NetworkTableInstance.getDefault();
        try {
            robot = new Numbers();
            robot.drive.resetPose(new Pose2d(2.6, 4.0345, Rotation2d.fromDegrees(180)));
            robot.startTeleop();
            run(robot, 3);
            pad(.9, 0);
            run(robot, 3);
            assertTrue(robot.robotManager.normalScoreHeld(), "actual RT edge starts normal score intent");
            double initial = nt.getEntry("/Catalyst/RobotManager/CommandedRpm").getDouble(0);
            assertTrue(Double.isFinite(initial) && initial > ShooterConfig.IDLE_RPM);

            pad(.9, .6);
            run(robot, 2);
            assertEquals("DRIVER", nt.getEntry("/Catalyst/Numbers/Shared/HeadingOwner").getString(""));
            assertEquals("MANUAL TURN", robot.robotManager.blockedBy());
            assertEquals(RobotManagerState.PREPARE_SCORE, robot.robotManager.getState());
            for (int i = 0; i < 4; i++) {
                run(robot, 1);
                assertTrue(robot.robotManager.normalScoreHeld(), "yaw never releases RT or cancels its request");
                double target = nt.getEntry("/Catalyst/RobotManager/CommandedRpm").getDouble(0);
                assertTrue(Double.isFinite(target) && target > ShooterConfig.IDLE_RPM,
                        "flywheel retains a calculated shot target, not zero/idle, while yaw is held");
                assertNoShootingRequest(robot);
            }
            pad(.9, 0);
            run(robot, 3);
            assertEquals("NEW TAG FIX", robot.robotManager.blockedBy());
            assertNoShootingRequest(robot);
            assertTrue(nt.getEntry("/Catalyst/RobotManager/CommandedRpm").getDouble(0) > ShooterConfig.IDLE_RPM);
            double resumeDeadline = org.wpilib.system.Timer.getTimestamp() + .4;
            while (!nt.getEntry("/Catalyst/Numbers/Shared/HeadingOwner").getString("").equals("AIM")
                    && org.wpilib.system.Timer.getTimestamp() < resumeDeadline) {
                run(robot, 1);
                assertNoShootingRequest(robot);
            }
            assertEquals("AIM", nt.getEntry("/Catalyst/Numbers/Shared/HeadingOwner").getString(""),
                    "release resumes aim while feed waits; motion=" + robot.physics.motion() + "; localization=" + robot.localization.why());
            pad(0, 0);
            run(robot, 2);
            assertFalse(robot.robotManager.normalScoreHeld());
            assertEquals(RobotManagerState.IDLE, robot.robotManager.getState());
            assertNoShootingRequest(robot);
        } finally {
            if (robot != null) robot.endTeleop();
            Scheduler.getDefault().cancelAll();
            pad(0, 0);
            DriverStationSim.setEnabled(false);
            DriverStationSim.notifyNewData();
            HAL.shutdown();
        }
    }
}
