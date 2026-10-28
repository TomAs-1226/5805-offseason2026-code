package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.*;
import frc.lib.catalyst.physics.PhysicsSample;
import frc.lib.catalyst.physics.estimation.WheelMotionObserver;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

class AutoNavigationMotionTest {
  private static PhysicsSample sample(double time, double x, double speed, double acceleration) {
    return new PhysicsSample(time, new Pose2d(x, 1, Rotation2d.ZERO),
        new ChassisVelocities(speed, 0, 0), null, new Translation2d(acceleration, 0), 0);
  }

  @Test void aSmallTransientUsesTheInertialPoseWithoutManufacturingAPathStop() {
    var observer = new WheelMotionObserver();
    observer.update(sample(0, 2, 0, 0), 0);
    var guard = new PathMotionGuard(List.of(new PathPoint(2, 1, 0, 2), new PathPoint(4, 1, 0, 2)));
    var candidate = observer.update(sample(.02, 2.005, .25, 0), 0);
    assertEquals(WheelMotionObserver.Mode.INERTIAL, candidate.mode());
    assertFalse(candidate.usable(), "normal shooting retains its stricter motion gate");
    assertFalse(candidate.requiresAbsoluteFix());
    assertEquals(2, candidate.pose().getX(), 1e-9, "navigation consumes the IMU bridge, not unchecked wheel travel");
    assertTrue(AutoNavigationMotion.usable(candidate, .02, 0, false));
    assertEquals(PathMotionGuard.Decision.TRACK, guard.update(.02, candidate.pose(),
        AutoNavigationMotion.usable(candidate, .02, 0, false)));
    var settled = observer.update(sample(.04, 2.01, .25, 12.5), 0);
    assertTrue(settled.usable(), "the aligned next acceleration sample clears the unconfirmed candidate");
    assertEquals(PathMotionGuard.Decision.TRACK, guard.update(.04, settled.pose(),
        AutoNavigationMotion.usable(settled, .04, 0, false)));
  }

  @Test void missingAccelerationSlipImpactStaleFramesAndConfirmedFaultsStillHold() {
    var observer = new WheelMotionObserver();
    observer.update(sample(0, 2, 0, 0), 0);
    var candidate = observer.update(sample(.02, 2.005, .25, 0), 0);
    assertFalse(AutoNavigationMotion.usable(candidate, .13, 0, false));
    assertFalse(AutoNavigationMotion.usable(candidate, .01, 0, false));
    assertFalse(AutoNavigationMotion.usable(candidate, .02, .5, false));
    assertFalse(AutoNavigationMotion.usable(candidate, .02, 0, true));
    var missing = observer.update(new PhysicsSample(.04, new Pose2d(2.01, 1, Rotation2d.ZERO),
        new ChassisVelocities(.25, 0, 0), null, null, 0), 0);
    assertFalse(AutoNavigationMotion.usable(missing, .04, 0, false));
    observer.seedAtRest(new Pose2d(2, 1, Rotation2d.ZERO), 1);
    for (int i = 1; i <= 50; i++) {
      var fault = observer.update(sample(1 + i * .02, 2 + i * .08, 4, 0), 0);
      assertFalse(AutoNavigationMotion.usable(fault, 1 + i * .02, 0, false),
          "large disagreement never advances even before the fault is latched");
    }
    assertTrue(observer.state().requiresAbsoluteFix());
  }

  @Test void theObserverBudgetStillExpiresEvenForASmallPersistentCandidate() {
    var observer = new WheelMotionObserver();
    observer.update(sample(0, 2, 0, 0), 0);
    for (int i = 1; i <= 40; i++) observer.update(sample(i * .02, 2 + .25 * i * .02, .25, 0), 0);
    assertEquals(WheelMotionObserver.Mode.UNCERTAIN, observer.state().mode());
    assertFalse(AutoNavigationMotion.usable(observer.state(), .8, 0, false));
  }
}
