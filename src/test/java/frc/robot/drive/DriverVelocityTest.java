package frc.robot.drive;

import static org.junit.jupiter.api.Assertions.*;
import frc.lib.catalyst.autonomy.VelocityLimiter;
import frc.lib.catalyst.util.DriverProfile;
import frc.lib.catalyst.physics.PhysicsCore;
import frc.lib.catalyst.physics.constraints.PhysicsConstraints;
import frc.lib.catalyst.physics.model.RobotModel;
import frc.lib.catalyst.physics.model.StabilityModel;
import org.wpilib.math.geometry.Translation2d;
import org.junit.jupiter.api.Test;

class DriverVelocityTest {
  @Test void shadowRawTranslationOnlyUsesTheExplicitHeldHubCeiling() {
    assertArrayEquals(new double[]{3,4},DriverVelocity.cap(3,4,Double.POSITIVE_INFINITY),0,
        "Y/feed or released hub request retains raw shadow semantics");
    var capped=DriverVelocity.cap(3,4,.75);
    assertEquals(.75,Math.hypot(capped[0],capped[1]),1e-12);
  }
  @Test void veteranDoesNotEraseTheSmallComponentOfADiagonalStickInput() {
    var profile = DriverProfile.builder().deadband(.02).build();
    assertEquals(0, profile.apply(.01), 0, "previous per-axis deadband erases the sideways input");
    var shaped = DriverVelocity.shapeTranslation(profile, DriverPreset.VETERAN, .8, .01);
    assertTrue(shaped[1] > 0, "a small diagonal component remains outside the centre circle");
    assertEquals(.01 / .8, shaped[1] / shaped[0], 1e-12);
  }

  @Test void veteranDeadbandIsACircleRatherThanTwoAxisStrips() {
    var profile = DriverProfile.builder().deadband(.02).build();
    assertArrayEquals(new double[] {0, 0},
        DriverVelocity.shapeTranslation(profile, DriverPreset.VETERAN, .01, .01), 0);
    var outside = DriverVelocity.shapeTranslation(profile, DriverPreset.VETERAN, .016, .016);
    assertTrue(outside[0] > 0 && outside[1] > 0, "the diagonal is outside the circular deadband");
    assertEquals(outside[0], outside[1], 1e-12);
  }

  @Test void veteranPreservesAllStickAnglesWithEveryCurveAndRespectsTheSpeedCap() {
    for (var curve : DriverProfile.Curve.values()) {
      var profile = DriverProfile.builder().deadband(.02).curve(curve).maxSpeed(.7).build();
      for (int degrees = 0; degrees < 360; degrees++) {
        double angle = Math.toRadians(degrees);
        for (double radius : new double[] {.03, .2, .8, 1.0, 1.3}) {
          double x = radius * Math.cos(angle), y = radius * Math.sin(angle);
          var shaped = DriverVelocity.shapeTranslation(profile, DriverPreset.VETERAN, x, y);
          assertEquals(0, x * shaped[1] - y * shaped[0], 1e-12, "direction must not bend toward an axis");
          assertTrue(x * shaped[0] + y * shaped[1] > 0, "direction must not reverse or disappear");
          assertTrue(Math.hypot(shaped[0], shaped[1]) <= .7 + 1e-12);
        }
      }
    }
  }

  @Test void everyPresetKeepsItsCurveAndCapWithoutBendingAnyStickAngle() {
    for (var preset : DriverPreset.values()) {
      for (var curve : DriverProfile.Curve.values()) {
        var profile = DriverProfile.builder().deadband(.02).curve(curve).maxSpeed(.7).build();
        for (int degrees = 0; degrees < 360; degrees++) {
          double angle = Math.toRadians(degrees), radius = .8;
          double x = radius * Math.cos(angle), y = radius * Math.sin(angle);
          var shaped = DriverVelocity.shapeTranslation(profile, preset, x, y);
          assertEquals(profile.apply(radius), Math.hypot(shaped[0], shaped[1]), 1e-12);
          assertEquals(0, x * shaped[1] - y * shaped[0], 1e-12);
        }
      }
    }
  }

  @Test void invalidStickCoordinatesCannotRequestTranslation() {
    var profile = DriverProfile.builder().build();
    for (var preset : DriverPreset.values()) {
      for (double[] xy : new double[][] {{Double.NaN, 1}, {1, Double.POSITIVE_INFINITY}, {Double.NEGATIVE_INFINITY, 0}}) {
        assertArrayEquals(new double[] {0, 0}, DriverVelocity.shapeTranslation(profile, preset, xy[0], xy[1]), 0);
      }
    }
  }

  @Test void invalidNativeInputsBecomeOneZeroRequestInEitherLiveMode() {
    for (boolean closedLoop : new boolean[] {false, true}) {
      var drive = new FieldAbsoluteDrive(() -> closedLoop);
      for (double[] invalid : new double[][] {
          {Double.NaN, 1, 2}, {1, Double.POSITIVE_INFINITY, 2}, {1, 2, Double.NEGATIVE_INFINITY}}) {
        var request = drive.request(invalid[0], invalid[1], invalid[2]);
        assertEquals(0, request.VelocityX, 0);
        assertEquals(0, request.VelocityY, 0);
        assertEquals(0, request.RotationalRate, 0);
      }
    }
  }

  @Test void staleInvalidAndFutureDriverDecisionsCannotRemainFresh() {
    assertTrue(FieldAbsoluteDrive.freshDecision(10, 10, .1));
    assertTrue(FieldAbsoluteDrive.freshDecision(10.09, 10, .1));
    assertFalse(FieldAbsoluteDrive.freshDecision(10.11, 10, .1));
    assertFalse(FieldAbsoluteDrive.freshDecision(9.99, 10, .1));
    assertFalse(FieldAbsoluteDrive.freshDecision(Double.NaN, 10, .1));
    assertFalse(FieldAbsoluteDrive.freshDecision(10, Double.POSITIVE_INFINITY, .1));
  }

  @Test void lessLaunchMarginRetainsThePhysicalLimitAndPresetCeiling() {
    var model = RobotModel.builder().massKg(139.8 * .45359237)
        .footprintMeters(23.5 * .0254, 22 * .0254).wheelRadiusMeters(.0508)
        .centerOfMassHeightMeters(.25).coefficientOfFriction(1.1).build();
    var physics = PhysicsCore.builder().robotModel(model).clock(() -> 0)
        .withLogging(false).withAlerts(false).build();
    var normal = PhysicsConstraints.builder().physics(physics)
        .stability(StabilityModel.ofChassisOnly(model)).build();
    var responsive = PhysicsConstraints.builder().physics(physics)
        .stability(StabilityModel.ofChassisOnly(model)).usableFraction(.95).build();
    var direction = new Translation2d(0, -1);
    double physical = physics.drivetrainModel().maxSafeAccelerationMpsSq();
    double oldLaunch = Math.min(DriverPreset.NEUTRAL.accelMpsSq, normal.maxAccelerationMpsSq(direction));
    double newLaunch = Math.min(DriverPreset.NEUTRAL.accelMpsSq, responsive.maxAccelerationMpsSq(direction));
    assertTrue(newLaunch > oldLaunch);
    assertTrue(newLaunch <= physical && newLaunch <= DriverPreset.NEUTRAL.accelMpsSq);
    assertEquals(normal.maxAccelerationMpsSq(direction) * .95 / .85,
        responsive.maxAccelerationMpsSq(direction), 1e-9);
  }

  @Test void fullSpeedReversalBrakesBeforeLaunchingInTheOppositeDirection() {
    var limiter = new VelocityLimiter();
    limiter.reset(0, 4.020836);
    boolean reversed = false;
    for (int i = 0; i < 20; i++) {
      double[] before = limiter.velocity();
      double[] command = DriverVelocity.limit(limiter, .02, 0, -4.020836, 10, 12,
          Double.POSITIVE_INFINITY);
      assertEquals(0, command[0], 1e-12);
      double change = Math.abs(command[1] - before[1]);
      assertTrue(change <= (before[1] > 0 ? 12 : 10) * .02 + 1e-12);
      if (command[1] < 0) reversed = true;
    }
    assertTrue(reversed, "opposed full-stick motion must cross zero within 400 ms at the preset's braking bound");
  }

  @Test void diagonalDirectionChangeUsesOneVectorAccelerationBudget() {
    var limiter = new VelocityLimiter();
    limiter.reset(0, 0);
    double[] command = DriverVelocity.limit(limiter, .02, 4, 4, 10, 12,
        Double.POSITIVE_INFINITY);
    assertEquals(.2, Math.hypot(command[0], command[1]), 1e-12,
        "two axes must not each spend the full acceleration budget");
    assertEquals(command[0], command[1], 1e-12);
  }

  @Test void fullStickBehindAScoringCapDoesNotDelayAStrafeReversal() {
    var limiter = new VelocityLimiter();
    for (int i = 0; i < 100; i++) DriverVelocity.limit(limiter, .02, 0, 5, 9, 10, .75);
    assertEquals(.75, limiter.velocity()[1], 1e-9);
    double[] command = null;
    for (int i = 0; i < 5; i++) {
      command = DriverVelocity.limit(limiter, .02, 0, -5, 9, 10, .75);
      assertTrue(Math.hypot(command[0], command[1]) <= .75 + 1e-9);
    }
    assertTrue(command[1] < 0, "reversal starts within 100 ms at the allowed speed, not after braking from 5 m/s");
  }

  @Test void enteringAShootingCapRemovesHiddenSpeedAndReleasingItStillRamps() {
    var limiter = new VelocityLimiter();
    limiter.reset(3, 4);
    double[] capped = DriverVelocity.limit(limiter, .02, 3, 4, 9, 10, .75);
    assertEquals(.75, Math.hypot(capped[0], capped[1]), 1e-9);
    double[] released = DriverVelocity.limit(limiter, .02, 3, 4, 9, 10, Double.POSITIVE_INFINITY);
    assertEquals(.93, Math.hypot(released[0], released[1]), 1e-9,
        "cap release must ramp from the sent command, not restore the hidden 5 m/s");
  }

  @Test void uncappedDrivingRetainsTheExistingVectorBrakeAndAccelerationLimits() {
    var limited = new VelocityLimiter();
    var original = new VelocityLimiter();
    limited.reset(0, 4);
    original.reset(0, 4);
    for (int i = 0; i < 70; i++) {
      assertArrayEquals(original.limit(.02, 0, -4, 9, 10),
          DriverVelocity.limit(limited, .02, 0, -4, 9, 10, Double.POSITIVE_INFINITY), 1e-9);
    }
  }
}
