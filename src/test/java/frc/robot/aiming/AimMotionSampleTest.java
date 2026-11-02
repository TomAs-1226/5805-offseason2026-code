package frc.robot.aiming;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

class AimMotionSampleTest {
  @Test void ageProjectionKeepsFieldMotionCoherentWhileHeadingTurns() {
    for (double heading : new double[] {0, Math.PI / 2, Math.PI, -Math.PI / 2}) {
      var pose = new Pose2d(3, 4, Rotation2d.fromRadians(heading));
      var sample = AimMotionSample.project(pose, new Translation2d(.7, -.2), 2, .035, .035, true);
      assertTrue(sample.valid());
      assertEquals(3 + .7 * .035, sample.x(), 1e-12);
      assertEquals(4 - .2 * .035, sample.y(), 1e-12);
      assertEquals(heading + .07, sample.headingRad(), 1e-12);
      double c = Math.cos(sample.headingRad()), s = Math.sin(sample.headingRad());
      assertEquals(.7, sample.robotVx() * c - sample.robotVy() * s, 1e-12);
      assertEquals(-.2, sample.robotVx() * s + sample.robotVy() * c, 1e-12);
    }
  }
  @Test void noAgeHasNoProjectionAndStaleFutureOrUnknownMotionIsNotInvented() {
    var pose = new Pose2d(3, 4, Rotation2d.fromRadians(1));
    var field = new Translation2d(.7, -.2);
    assertEquals(3, AimMotionSample.project(pose, field, .5, 0, .035, true).x());
    for (double age : new double[] {-.001, .03501, Double.NaN, Double.POSITIVE_INFINITY})
      assertFalse(AimMotionSample.project(pose, field, .5, age, .035, true).valid());
    assertFalse(AimMotionSample.project(pose, field, Double.NaN, .01, .035, true).valid());
    assertFalse(AimMotionSample.project(pose, field, .5, .01, .035, false).valid());
    assertFalse(AimMotionSample.project(pose, new Translation2d(Double.NaN, 0), .5, 0, .035, true).valid());
  }
}
