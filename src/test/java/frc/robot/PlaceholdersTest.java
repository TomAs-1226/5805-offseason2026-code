package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.Placeholders.Entry;
import frc.robot.Placeholders.Kind;
import java.util.List;
import org.junit.jupiter.api.Test;

/** The registry of unmeasured constants: what it records, what it forgets, and what it refuses. */
class PlaceholdersTest {

  @Test
  void markingHandsTheValueBackUnchangedAndRemembersItsKind() {
    Placeholders p = new Placeholders();
    Object mount = new Object();
    assertEquals(3, p.mark(Kind.DRIVE_WIRING, "FL_DRIVE", 3));
    assertEquals(2.0, p.mark(Kind.DRIVE_CALIBRATION, "WHEEL_RADIUS_IN", 2.0), 0.0);
    assertSame(mount, p.mark(Kind.OTHER, "MOUNT", mount));
    assertEquals(List.of(new Entry("FL_DRIVE", Kind.DRIVE_WIRING),
        new Entry("WHEEL_RADIUS_IN", Kind.DRIVE_CALIBRATION), new Entry("MOUNT", Kind.OTHER)), p.all());
    assertEquals(List.of("FL_DRIVE", "WHEEL_RADIUS_IN", "MOUNT"), p.names(), "declaration order");
    assertEquals(List.of("WHEEL_RADIUS_IN"), p.namesOf(Kind.DRIVE_CALIBRATION));
  }

  @Test
  void aMeasurementResolvesItsPlaceholderOnce() {
    Placeholders p = new Placeholders();
    p.mark(Kind.WHEEL_ZERO, "FL_OFFSET_ROT", 0.0);
    p.mark(Kind.WHEEL_ZERO, "FR_OFFSET_ROT", 0.0);
    assertTrue(p.resolve("FL_OFFSET_ROT"));
    assertFalse(p.resolve("FL_OFFSET_ROT"), "already measured");
    assertFalse(p.resolve("NEVER_MARKED"));
    assertFalse(p.contains("FL_OFFSET_ROT"));
    assertTrue(p.contains("FR_OFFSET_ROT"));
    assertEquals(1, p.size());
  }

  @Test
  void aNameMarkedTwiceIsRefused() {
    Placeholders p = new Placeholders();
    p.mark(Kind.OTHER, "MASS_KG", 60.0);
    assertThrows(IllegalArgumentException.class, () -> p.mark(Kind.OTHER, "MASS_KG", 55.0));
    assertThrows(IllegalArgumentException.class, () -> p.mark(Kind.OTHER, " ", 1.0));
  }

  @Test
  void theRobotsListCoversTheWholeDrivetrain() {
    List<String> names = Constants.placeholders();
    // The mechanism buses are wiring until confirmed; the ratios and the wheel are calibration until
    // measured. If one of these was replaced by a bare number, it was measured - or someone skipped
    // a step, which is what this test is for. The drivetrain ids and its bus left this list on
    // 2026-10-06: read from the robot, named per corner in Tuner X.
    for (String n : List.of("SHOOTER_BUS", "SENSOR_BUS", "INTAKE_BUS",
        "EXTENDER_BUS", "TunerConstants.DRIVE_GEAR_RATIO", "TunerConstants.COUPLING_RATIO",
        "TunerConstants.WHEEL_RADIUS_IN")) {
      assertTrue(names.contains(n), n + " is no longer a placeholder - was it measured on the robot?");
    }
  }
}
