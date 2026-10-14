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

/** Real Physics Core + localization + path policy, WITHOUT ideal simulated camera fixes. */
class NumbersMotionIntegrityTest {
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
    @Test void allWheelSpinOnFlatGroundCannotDeclareBumpArrivalOrFeedOnEitherAlliance() {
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
