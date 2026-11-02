package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.*;
import frc.lib.catalyst.physics.estimation.WheelMotionObserver;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

class AutoNavigationMotionTest {
  private static AutoNavigationMotion.Frame frame(double x, double timestamp, boolean valid) {
    return new AutoNavigationMotion.Frame(new Pose2d(x, 1, Rotation2d.k180deg), timestamp, valid, .5, 0, 0);
  }

  @Test void poseAndUsabilityConsumeTheSameCopiedNativeFrame() {
    var supplied = new AtomicReference<>(frame(2, 1, true));
    var reads = new AtomicInteger();
    var navigation = new AutoNavigationMotion(() -> { reads.incrementAndGet(); return supplied.get(); }, () -> 1.01);
    assertFalse(navigation.usable(), "no previous capture can stand in for the path's next pose");
    assertEquals(2, navigation.pose().getX());
    supplied.set(frame(7, 1.01, false));
    assertTrue(navigation.usable(), "validity belongs to the captured pose, not a different native frame");
    assertEquals(1, reads.get());
    assertEquals(7, navigation.pose().getX());
    assertFalse(navigation.usable());
    assertEquals(2, reads.get());
  }

  @Test void staleFutureInvalidAndNonfiniteNativeFramesCannotNavigate() {
    double[] clock = {1.01};
    var supplied = new AtomicReference<>(frame(2, 1, true));
    var navigation = new AutoNavigationMotion(supplied::get, () -> clock[0]);
    navigation.pose();
    assertTrue(navigation.usable());
    clock[0] = 1.036;
    assertFalse(navigation.usable(), "35ms freshness is rechecked when the path validates its pose");
    clock[0] = .99;
    assertFalse(navigation.usable());
    clock[0] = 1.01;
    for (var bad : new AutoNavigationMotion.Frame[] {frame(2, 1, false), frame(Double.NaN, 1, true),
        frame(2, Double.NaN, true), new AutoNavigationMotion.Frame(new Pose2d(2, 1, Rotation2d.ZERO),
            1, true, Double.NaN, 0, 0)}) {
      supplied.set(bad);
      navigation.pose();
      assertFalse(navigation.usable());
    }
  }

  @Test void conventionalNavigationDoesNotCertifyOrRepairShootingMotionQuality() {
    var observer = new WheelMotionObserver();
    observer.invalidate(1, "independent motion still unqualified");
    var strictMotion = observer.state();
    assertFalse(strictMotion.usable());
    assertTrue(strictMotion.requiresAbsoluteFix());
    var navigation = new AutoNavigationMotion(() -> frame(3, 1, true), () -> 1.01);
    assertEquals(3, navigation.pose().getX());
    assertTrue(navigation.usable(), "auto deliberately accepts conventional odometry without inertial certification");
    assertSame(strictMotion, observer.state(), "navigation cannot clear the shot observer's fault");
    assertFalse(observer.state().usable());
    assertTrue(observer.state().requiresAbsoluteFix());
  }
}
