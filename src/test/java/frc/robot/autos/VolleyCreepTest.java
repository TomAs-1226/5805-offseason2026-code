package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;

class VolleyCreepTest {
  private static final Translation2d STOP = new Translation2d(1.85, 5.464);

  @Test
  void aCameraCorrectionAfterTheBumpDrivesTheRestOfTheWayUnderTheShotCap() {
    // CAMIS Q17: stopped on the wheels' pose, then the cameras put the robot at x 2.56.
    var creep = new VolleyCreep();
    double[] v = creep.velocity(new Translation2d(2.56, 5.54), STOP);
    assertTrue(v[0] < 0, "toward the shot point, away from the bump");
    assertEquals(VolleyCreep.MAX_MPS, Math.hypot(v[0], v[1]), 1e-9);
    assertTrue(Math.hypot(v[0], v[1]) < frc.robot.aiming.ShotAim.SCORE_SPEED_CAP_MPS);
  }

  @Test
  void itHoldsWhenThereAndKeepsGoingUntilClose() {
    var creep = new VolleyCreep();
    assertEquals(0, Math.hypot(creep.velocity(new Translation2d(2.05, 5.464), STOP)[0], 0), 1e-9,
        "a 20 cm gap is not worth moving for");
    assertTrue(creep.velocity(new Translation2d(2.20, 5.464), STOP)[0] < 0);
    assertTrue(creep.velocity(new Translation2d(2.00, 5.464), STOP)[0] < 0, "started, it finishes the gap");
    assertEquals(0, creep.velocity(new Translation2d(1.92, 5.464), STOP)[0], 1e-9);
  }

  @Test
  void anImplausibleGapOrNoTargetHoldsStill() {
    var creep = new VolleyCreep();
    double[] far = creep.velocity(new Translation2d(4.0, 5.464), STOP);
    assertEquals(0, Math.hypot(far[0], far[1]), 1e-9);
    double[] none = creep.velocity(new Translation2d(2.6, 5.464), null);
    assertEquals(0, Math.hypot(none[0], none[1]), 1e-9);
  }
}
