package frc.robot.localization;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

class CameraShotEligibilityTest {
  private static FreshVisionShot qualified() {
    var gate = new FreshVisionShot();
    for (int i = 0; i <= 50; i++) {
      double now = 1 + i * .01;
      gate.recordMotion(now, .6, 0);
      if (i >= 10 && i % 5 == 0) {
        double capture = now - .08;
        gate.recordCamera(capture, 9 + .6 * (capture - 1), 4, .02, .06);
      }
    }
    assertTrue(gate.canScore(1.5, 0, .6, 0, .9));
    return gate;
  }

  private static boolean aim(FreshVisionShot gate, boolean teleop, boolean auto, double now) {
    return CameraShotEligibility.canAim(gate, teleop, auto, true, true, true,
        new Pose2d(9, 4, Rotation2d.ZERO), now, 0, .6, .9);
  }

  @Test void autonomousAndTeleopUseTheSameActualCameraCertificate() {
    var gate = qualified();
    assertTrue(aim(gate, true, false, 1.5));
    assertTrue(aim(gate, false, true, 1.5));
    assertFalse(aim(gate, false, false, 1.5));
    assertFalse(aim(new FreshVisionShot(), false, true, 1.5),
        "fresh conventional navigation by itself cannot authorize auto aiming or feeding");
  }

  @Test void shortDropoutCarriesOnlyTheExistingBudgetInBothModes() {
    var gate = qualified();
    for (int i = 51; i <= 155; i++) gate.recordMotion(1 + i * .01, .6, 0);
    assertTrue(aim(gate, false, true, 2.55));
    assertTrue(gate.canScore(2.55, 0, .6, 0, .9));
    assertFalse(gate.canScore(2.55, 0, .6, Double.NaN, .9));
    for (int i = 156; i <= 201; i++) gate.recordMotion(1 + i * .01, .6, 0);
    assertFalse(aim(gate, false, true, 3.01));
    assertFalse(gate.canScore(3.01, 0, .6, 0, .9));
  }

  @Test void nativePoseFreshnessTagSwitchAndFaultProtectionsStillApply() {
    var gate = qualified();
    var pose = new Pose2d(9, 4, Rotation2d.ZERO);
    for (int disabled = 0; disabled < 3; disabled++) {
      assertFalse(CameraShotEligibility.canAim(gate, false, true, disabled != 0,
          disabled != 1, disabled != 2, pose, 1.5, 0, .6, .9));
    }
    for (double age : new double[] {-.01, .036, Double.NaN})
      assertFalse(CameraShotEligibility.canAim(gate, false, true, true, true, true,
          pose, 1.5, age, .6, .9));
    assertFalse(CameraShotEligibility.canAim(gate, false, true, true, true, true,
        new Pose2d(20, 4, Rotation2d.ZERO), 1.5, 0, .6, .9));
    gate.invalidateBefore(1.6);
    gate.recordMotion(1.51, .6, 0);
    assertFalse(aim(gate, false, true, 1.51));
  }
}
