package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.*;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import frc.lib.catalyst.physics.PhysicsCore;
import frc.lib.catalyst.physics.PhysicsSample;
import frc.lib.catalyst.physics.model.RobotModel;
import frc.robot.localization.LocalizationStatus;

/** Strict guarded motion/localization checks without ideal fixes; conventional auto navigation is tested separately. */
class NumbersMotionIntegrityTest {
    @Test void authoredStartLaunchNeedsNoTagsWhenWheelAndImuAxesAgreeOnEitherAlliance() {
        for (boolean red : new boolean[] {false, true}) {
            double[] time = {0};
            var physics = core(time);
            var start = launchSample(0, red, false).pose();
            physics.update(launchSample(0, red, false));
            time[0] = .2;
            physics.update(launchSample(.2, red, false));
            assertTrue(physics.motion().requiresAbsoluteFix(), "establish a real pre-start sampling-gap fault");
            time[0] = 1;
            physics.seedMotionAtRest(start);
            assertTrue(physics.motion().usable(), "an explicitly validated stationary start clears the old fault");
            physics.update(new PhysicsSample(.99, Pose2d.ZERO, new ChassisVelocities(), null,
                    Translation2d.ZERO, 0));
            assertTrue(physics.motion().usable(), "a cached frame10ms before the reset cannot re-fault the start");
            assertEquals(start, physics.motion().pose(), "the cached old pose cannot undo the authored start");
            var path = List.of(new PathPoint(start.getX(), start.getY(), start.getRotation().getDegrees(), 2),
                    new PathPoint(start.getX() + (red ? -4 : 4), start.getY(), start.getRotation().getDegrees(), 2));
            var guard = new PathMotionGuard(path);
            var localization = new LocalizationStatus(new LocalizationStatus.Config());
            for (int i = 1; i <= 250; i++) {
                double elapsed = i * .02;
                time[0] = 1 + elapsed;
                var launch = launchSample(elapsed, red, false);
                physics.update(new PhysicsSample(time[0], launch.pose(), launch.robotRelativeSpeeds(),
                        launch.moduleStates(), launch.robotRelativeAcceleration(), launch.yawRateRadPerSec()));
                var motion = physics.motion();
                assertTrue(motion.usable(), "a fresh authored start and aligned launch must remain usable: " + motion);
                assertEquals(PathMotionGuard.Decision.TRACK, guard.update(time[0], motion.pose(), motion.usable()));
                localization.update(time[0], true, false, true, false);
                assertFalse(localization.healthy(), "no simulated tag or independent fix was fabricated");
            }
            assertTrue(physics.motion().pose().getTranslation().getDistance(start.getTranslation()) > 4);
        }
    }

    @Test void quarterTurnAccelerationMismatchStillStopsNavigationAfterTheSameAuthoredStart() {
        for (boolean red : new boolean[] {false, true}) {
            double[] time = {0};
            var physics = core(time);
            physics.seedMotionAtRest(launchSample(0, red, true).pose());
            boolean faulted = false;
            for (int i = 1; i <= 50; i++) {
                time[0] = i * .02;
                physics.update(launchSample(time[0], red, true));
                faulted |= physics.motion().requiresAbsoluteFix();
            }
            assertTrue(faulted, "a quarter-turn mount error contradicts the measured wheel launch");
            assertFalse(physics.motion().usable(), "the mount correction must not weaken motion-fault protection");
        }
    }

    private static PhysicsSample launchSample(double t, boolean red, boolean quarterTurnImu) {
        double direction = red ? -1 : 1;
        var heading = Rotation2d.fromDegrees(red ? 90 : -90);
        double speed = Math.min(t, .6) * 2;
        double travel = t <= .6 ? t * t : .36 + 1.2 * (t - .6);
        var fieldVelocity = new Translation2d(direction * speed, 0);
        var robotVelocity = fieldVelocity.rotateBy(heading.unaryMinus());
        var acceleration = new Translation2d(direction * (t <= .6 ? 2 : 0), 0)
                .rotateBy(heading.unaryMinus());
        if (quarterTurnImu) acceleration = acceleration.rotateBy(Rotation2d.fromDegrees(90));
        return new PhysicsSample(t, new Pose2d((red ? 16 - 4.43 : 4.43) + direction * travel,
                red ? 8.07 - 7.45 : 7.45, heading),
                new ChassisVelocities(robotVelocity.getX(), robotVelocity.getY(), 0), null, acceleration, 0);
    }

    private static PhysicsCore core(double[] time) {
        return PhysicsCore.builder().robotModel(RobotModel.builder().massKg(63.4)
                .footprintMeters(.86, .90).centerOfMassHeightMeters(.25).build())
                .withMotionObserver(true).withLogging(false).withAlerts(false).clock(() -> time[0]).build();
    }
    private static PhysicsSample sample(double t, double x, double speed, boolean red, double accel) {
        return new PhysicsSample(t, new Pose2d(red ? 16 - x : x, 5.46,
                red ? Rotation2d.k180deg : Rotation2d.ZERO),
                new ChassisVelocities(speed, 0, 0), null, new Translation2d(accel, 0), 0);
    }
    @Test void strictObserverRejectsWheelspinAndKeepsNormalShotPoseUnhealthyOnEitherAlliance() {
        for (boolean red : new boolean[] {false, true}) {
            double[] time = {0};
            var physics = core(time);
            var config = new LocalizationStatus.Config();
            config.maxPhysicalSpeedMps = 6;
            var localization = new LocalizationStatus(config);
            var path = List.of(new PathPoint(red ? 14 : 2, 5.46, red ? 180 : 0, 3),
                    new PathPoint(red ? 10 : 6, 5.46, red ? 180 : 0, 3));
            var follower = new PathFollower(path, PathFollower.Limits.DEFAULT);
            var guard = new PathMotionGuard(path);
            var arrival = new AutoRoutines.PathArrival();
            physics.update(sample(0, 2, 0, red, 0));
            localization.recordFix(0, 0);
            int feedRequests = 0;
            for (int i = 1; i <= 200; i++) {
                time[0] = .02 * i;
                physics.update(sample(time[0], 2 + 4 * time[0], 4, red, 0));
                var motion = physics.motion();
                var p = motion.pose();
                localization.update(time[0], true, true, true, !motion.usable(),
                        p.getX(), p.getY(), motion.fieldVelocity().getNorm(),
                        physics.health().isHealthy(), physics.quality().translationStdDevMeters());
                if (guard.update(time[0], p, motion.usable()) == PathMotionGuard.Decision.TRACK) {
                    var out = follower.update(p.getX(), p.getY(), p.getRotation().getDegrees(), .02);
                    arrival.observe(out);
                    if (out.arrived() && localization.healthy()) feedRequests++;
                }
                assertFalse(localization.healthy(), "a recent pre-spin fix cannot authorize normal feeding");
            }
            assertFalse(arrival.reached());
            assertEquals(0, feedRequests);
            assertTrue(physics.motion().pose().getTranslation()
                    .getDistance(new Translation2d(path.get(0).x(), path.get(0).y())) < .10);
        }
    }
    @Test void cleanMotionStillCarriesLastGoodFixWithoutAnyNewCameraObservation() {
        double[] time = {0};
        var physics = core(time);
        var config = new LocalizationStatus.Config();
        config.maxPhysicalSpeedMps = 6;
        var localization = new LocalizationStatus(config);
        physics.update(sample(0, 2, .5, false, 0));
        assertTrue(physics.observe(frc.lib.catalyst.physics.observation.PoseObservation.of(
                physics.motion().pose(), 0, "single starting tag fix")));
        localization.recordFix(0, 0);
        for (int i = 1; i <= 200; i++) {
            time[0] = i * .02;
            physics.update(sample(time[0], 2 + .5 * time[0], .5, false, 0));
            var motion = physics.motion();
            assertTrue(motion.usable());
            localization.update(time[0], true, true, true, !motion.usable(),
                    motion.pose().getX(), motion.pose().getY(), .5,
                    physics.health().isHealthy() && physics.health().sampleAgeSeconds() <= .25,
                    physics.quality().translationStdDevMeters());
        }
        assertTrue(localization.healthy());
        assertTrue(localization.trustworthy());
        assertEquals(4, localization.secondsSinceFix(time[0]), 1e-9);
    }
}
