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
  void confirmedRollerBusAndRightIdKeepUnverifiedLeftIdMarked() {
    // Load the device plan as robot startup does, including the nested mechanism constants.
    Constants.canPlan();
    List<String> names = Constants.placeholders();
    // Thomas confirmed can_s4 and right roller 31; the left roller id remains unverified.
    assertFalse(names.contains("INTAKE_BUS"));
    assertFalse(names.contains("Mechanisms.INTAKE_RIGHT"));
    for (String n : List.of("Mechanisms.INTAKE_LEFT")) {
      assertTrue(names.contains(n), n + " must remain a placeholder until the device is identified");
    }
  }
}
