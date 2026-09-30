package frc.robot.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.drive.FieldAssist.Mode;
import org.junit.jupiter.api.Test;

/**
 * FieldAssist against 581's geometry. The blue outpost trench's centre is (4.626, 0.644), its
 * alliance-zone mouth (4.029, 0.644); the blue outpost bump's centre is (4.626, 2.475), its hub-side
 * aim point (4.626, 2.784).
 */
class FieldAssistTest {

  @Test
  void drivingIntoTheTrenchBendsTheRobotOntoItsCentreLine() {
    assertEquals(Mode.TRENCH, FieldAssist.choose(2.5, 1.0, 2.0, 0.0, true, true));
    double[] v = FieldAssist.trenchVelocity(2.5, 1.0, 2.0, 0.0);
    assertEquals(2.0, Math.hypot(v[0], v[1]), 1e-9, "the speed is the driver's");
    assertTrue(v[1] < -0.5, "0.36 m left of the line: steered right, toward it: " + v[1]);
    assertTrue(v[0] > 1.5, "still mostly forward: " + v[0]);

    // Faster, it bends harder - up to 581's three quarters.
    double[] fast = FieldAssist.trenchVelocity(2.5, 1.0, 4.0, 0.0);
    assertTrue(Math.atan2(fast[1], fast[0]) < Math.atan2(v[1], v[0]));
    // On the line it leaves the driver alone.
    double[] on = FieldAssist.trenchVelocity(2.5, 0.6444996, 2.0, 0.0);
    assertEquals(0.0, on[1], 1e-6);
  }

  @Test
  void theTrenchAssistNeedsSpeedAndTheRightDirection() {
    assertEquals(Mode.NONE, FieldAssist.choose(2.5, 1.0, 0.6, 0.0, true, true), "under 0.75 m/s");
    assertEquals(Mode.NONE, FieldAssist.choose(2.5, 1.0, 0.0, -2.0, true, true), "driving at the wall");
    assertEquals(Mode.NONE, FieldAssist.choose(2.5, 1.0, 2.0, 0.0, false, true), "switched off");
    assertEquals(Mode.NONE, FieldAssist.choose(1.0, 4.0, 2.0, 0.0, true, true), "nowhere near a trench");
  }

  @Test
  void drivingAtTheBumpSquaresTheHeading() {
    assertEquals(Mode.BUMP, FieldAssist.choose(3.3, 2.5, 2.0, 0.0, true, true));
    assertEquals(Mode.NONE, FieldAssist.choose(3.3, 2.5, 0.4, 0.0, true, true), "under 0.5 m/s");
    assertEquals(Mode.NONE, FieldAssist.choose(3.3, 2.5, 0.0, 2.0, true, true), "driving along it");
    assertEquals(Mode.NONE, FieldAssist.choose(3.3, 2.5, 2.0, 0.0, true, false), "switched off");

    assertEquals(0.0, FieldAssist.bumpHeading(Math.toRadians(17)), 1e-12);
    assertEquals(Math.PI / 2, FieldAssist.bumpHeading(Math.toRadians(69)), 1e-12);
    assertEquals(-Math.PI, FieldAssist.bumpHeading(Math.toRadians(-143)), 1e-12);
  }

  @Test
  void theRedSideIsTheSameGeometryTurnedHalfAround() {
    // Red depot trench: centre (11.915, 0.644), alliance-zone mouth at x 12.512 - driven into going -x.
    assertEquals(Mode.TRENCH, FieldAssist.choose(14.0, 1.0, -2.0, 0.0, true, true));
    double[] v = FieldAssist.trenchVelocity(14.0, 1.0, -2.0, 0.0);
    assertTrue(v[1] < -0.5, "left of the line in field terms, steered toward it: " + v[1]);
  }
}
