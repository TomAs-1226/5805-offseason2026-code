package frc.robot;

import static org.junit.jupiter.api.Assertions.*;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import frc.lib.catalyst.physics.estimation.GyroWheelOdometry;
import frc.robot.drive.AutoTravelDrive;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.simulation.DriverStationSim;

/**
 * Characterizes actual Phoenix cumulative encoders/raw gyro, without perfect pose/velocity fixes.
 * The native simulator is not independent traction truth. This test checks whether the SDK's
 * reported sensor intervals satisfy the proposed gyro-constrained wheel model during clean motion.
 */
class NumbersGyroWheelNativeTest {
    private record Phase(int eligible, int accepted, int gaps, int stale,
            double maximumTranslationSpeed, double maximumYawSpeed, double rawYawTravel) {
        double acceptedFraction() { return eligible == 0 ? 0 : (double) accepted / eligible; }
    }

    @Test void coherentNativeTranslationAndYawProduceMostlyConsistentIntervals() throws Exception {
        assertTrue(HAL.initialize());
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        Thread.sleep(100);
        try (var drive = TunerConstants.createDrivetrain()) {
            drive.resetPose(new Pose2d(2, 4, Rotation2d.ZERO));
            Translation2d[] locations = drive.getModuleLocations();
            for (int i = 0; i < locations.length; i++) {
                System.out.printf("[gyro-wheel geometry] module=%d x=%.6f y=%.6f%n",
                        i, locations[i].getX(), locations[i].getY());
            }
            var travel = new AutoTravelDrive();
            Phase translation = sample(drive, travel, "translation", 1, 0);
            Phase yaw = sample(drive, travel, "yaw", 0, 1.5);
            Phase steering = sample(drive, travel, "changing-steering", .8, .8);
            travel.apply(drive, 0, 0, 0);
            assertAll(
                    () -> assertTrue(steering.eligible >= 20 && steering.maximumTranslationSpeed > .3
                            && steering.rawYawTravel > .1,"changing steering must actually exercise motion: " + steering),
                    () -> assertTrue(steering.acceptedFraction() >= .90,
                            "changing steering interval qualification: " + steering),
                    () -> assertTrue(translation.eligible >= 20, "too few coherent translation frames: " + translation),
                    () -> assertTrue(yaw.eligible >= 20, "too few coherent yaw frames: " + yaw),
                    () -> assertTrue(translation.maximumTranslationSpeed > .3,
                            "translation request must actually move native wheels: " + translation),
                    () -> assertTrue(yaw.maximumYawSpeed > .3 && yaw.rawYawTravel > .2,
                            "yaw request must actually change the native raw gyro: " + yaw),
                    () -> assertTrue(translation.acceptedFraction() >= .90,
                            "stable coherent translation interval qualification: " + translation),
                    () -> assertTrue(yaw.acceptedFraction() >= .90,
                            "stable coherent yaw interval qualification: " + yaw));
        } finally {
            DriverStationSim.setEnabled(false);
            DriverStationSim.notifyNewData();
        }
    }

    private static Phase sample(TunerConstants.TunerSwerveDrivetrain drive, AutoTravelDrive request,
            String label, double vx, double omega) throws Exception {
        var odometry = new GyroWheelOdometry(drive.getModuleLocations());
        SwerveDrivetrain.SwerveDriveState previous = null;
        double previousSimulationTime = Utils.getCurrentTimeSeconds();
        double previousPoll = previousSimulationTime;
        long started = System.nanoTime();
        int eligible = 0, accepted = 0, gaps = 0, stale = 0, logged = 0;
        double maximumTranslationSpeed = 0, maximumYawSpeed = 0, rawYawTravel = 0;
        while (System.nanoTime() - started < 1_800_000_000L) {
            double phaseTime = (System.nanoTime() - started) * 1e-9;
            boolean changing = label.equals("changing-steering");
            request.apply(drive, changing ? vx * Math.cos(1.3 * phaseTime) : vx,
                    changing ? vx * Math.sin(1.3 * phaseTime) : 0,
                    changing ? omega * Math.sin(1.5 * phaseTime) : omega);
            double now = Utils.getCurrentTimeSeconds();
            double simDt = now - previousSimulationTime;
            if (simDt > 0) drive.updateSimState(simDt, 12);
            previousSimulationTime = now;
            Thread.sleep(5);
            if (now - previousPoll < .020) continue;
            previousPoll = now;
            // getState() is shared with telemetry; use the SDK's documented captured copy.
            var frame = drive.getStateCopy();
            double age = Utils.getCurrentTimeSeconds() - frame.Timestamp;
            if (!drive.isOdometryValid() || !Double.isFinite(age) || age < 0 || age > .035) {
                stale++;
                continue;
            }
            if (previous != null && frame.Timestamp <= previous.Timestamp) continue;
            var estimate = odometry.update(frame.Timestamp, frame.Pose, frame.RawHeading, frame.ModulePositions);
            double elapsed = (System.nanoTime() - started) * 1e-9;
            maximumTranslationSpeed = Math.max(maximumTranslationSpeed,
                    Math.hypot(frame.Velocity.vx, frame.Velocity.vy));
            maximumYawSpeed = Math.max(maximumYawSpeed, Math.abs(frame.Velocity.omega));
            if (previous != null) {
                double dt = frame.Timestamp - previous.Timestamp;
                double deltaYaw = Math.IEEEremainder(frame.RawHeading.getRadians()
                        - previous.RawHeading.getRadians(), 2 * Math.PI);
                rawYawTravel += Math.abs(deltaYaw);
                if (dt > .1) gaps++;
                // Startup/steering acquisition and unobserved wall-clock gaps are reported, not
                // recast as coherent test motion. The production agreement thresholds are intact.
                if (elapsed >= .60 && dt > 0 && dt <= .1) {
                    eligible++;
                    if (estimate.valid() && estimate.initializedVelocity()) accepted++;
                    else if (logged++ < 5) logInterval(label, drive.getModuleLocations(), previous,
                            frame, age, estimate.reason());
                }
            }
            previous = frame;
        }
        Phase result = new Phase(eligible, accepted, gaps, stale,
                maximumTranslationSpeed, maximumYawSpeed, rawYawTravel);
        System.out.printf("[gyro-wheel native] phase=%s %s acceptedFraction=%.4f%n",
                label, result, result.acceptedFraction());
        return result;
    }

    private static void logInterval(String phase, Translation2d[] locations,
            SwerveDrivetrain.SwerveDriveState previous, SwerveDrivetrain.SwerveDriveState frame,
            double age, String reason) {
        double dt = frame.Timestamp - previous.Timestamp;
        double deltaYaw = Math.IEEEremainder(frame.RawHeading.getRadians()
                - previous.RawHeading.getRadians(), 2 * Math.PI);
        double poseYaw = frame.Pose.getRotation().minus(previous.Pose.getRotation()).getRadians();
        System.out.printf("[gyro-wheel rejected] phase=%s t=%.9f dt=%.6f age=%.6f rawYaw=%.6f"
                + " deltaRaw=%.6f deltaPoseYaw=%.6f nativeOmega=%.6f poseDx=%.6f poseDy=%.6f why=%s%n",
                phase, frame.Timestamp, dt, age, frame.RawHeading.getRadians(), deltaYaw, poseYaw,
                frame.Velocity.omega, frame.Pose.getX() - previous.Pose.getX(),
                frame.Pose.getY() - previous.Pose.getY(), reason);
        for (int i = 0; i < locations.length; i++) {
            var position = frame.ModulePositions[i];
            double ds = position.distance - previous.ModulePositions[i].distance;
            double centerX = ds * position.angle.getCos() + deltaYaw * locations[i].getY();
            double centerY = ds * position.angle.getSin() - deltaYaw * locations[i].getX();
            System.out.printf("[gyro-wheel module] i=%d distance=%.9f ds=%.9f oldAngleDeg=%.6f"
                    + " angleDeg=%.6f centerDx=%.9f centerDy=%.9f%n", i, position.distance, ds,
                    previous.ModulePositions[i].angle.getDegrees(), position.angle.getDegrees(),
                    centerX, centerY);
        }
    }
}
