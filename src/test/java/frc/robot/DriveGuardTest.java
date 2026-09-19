package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.DriveGuard.Use;
import frc.robot.DriveGuard.Verdict;
import frc.robot.Placeholders.Entry;
import frc.robot.Placeholders.Kind;
import java.util.List;
import org.junit.jupiter.api.Test;

/** When the drivetrain may move, and what the robot says when it may not. */
class DriveGuardTest {

  private static final Entry WIRING = new Entry("Drivetrain.FL_DRIVE", Kind.DRIVE_WIRING);
  private static final Entry ZERO = new Entry("FL_OFFSET_ROT", Kind.WHEEL_ZERO);
  private static final Entry RATIO = new Entry("TunerConstants.DRIVE_GEAR_RATIO", Kind.DRIVE_CALIBRATION);
  private static final Entry MASS = new Entry("Chassis.MASS_KG", Kind.OTHER);

  @Test
  void nothingLeftToMeasureDrives() {
    Verdict v = DriveGuard.check(Use.DRIVE, List.of(MASS), true);
    assertTrue(v.allowed());
    assertTrue(v.blocking().isEmpty());
    assertEquals("", v.message());
  }

  @Test
  void anyDrivetrainPlaceholderRefusesToDriveOnTheRobot() {
    for (Entry e : List.of(WIRING, ZERO, RATIO)) {
      Verdict v = DriveGuard.check(Use.DRIVE, List.of(MASS, e), true);
      assertFalse(v.allowed(), e.name());
      assertEquals(List.of(e.name()), v.blocking(), "a mass placeholder never blocks driving");
      assertTrue(v.message().startsWith("Numbers will not drive"), v.message());
      assertTrue(v.message().contains(e.name()), v.message());
      assertTrue(v.message().endsWith("The drivetrain is held still until then."), v.message());
    }
  }

  @Test
  void theModesThatMeasureRatiosMayRunBeforeTheRatiosAreKnown() {
    assertTrue(DriveGuard.check(Use.CALIBRATE, List.of(RATIO, MASS), true).allowed());
    // ...but never on an unconfirmed CAN plan or an unzeroed wheel: a wheel pointed the wrong way
    // measures nothing, and a "steer" id that is really a drive motor spins a wheel.
    assertFalse(DriveGuard.check(Use.CALIBRATE, List.of(RATIO, ZERO), true).allowed());
    assertFalse(DriveGuard.check(Use.CALIBRATE, List.of(WIRING), true).allowed());
    assertEquals(List.of("FL_OFFSET_ROT"), DriveGuard.check(Use.CALIBRATE, List.of(RATIO, ZERO), true).blocking());
  }

  @Test
  void theMessageSaysWhatToDoFirstThingsFirst() {
    String m = DriveGuard.check(Use.DRIVE, List.of(RATIO, ZERO, WIRING), true).message();
    int wire = m.indexOf("Find motor");
    int zero = m.indexOf("Zero the wheels");
    int measure = m.indexOf("Measure the ratios");
    assertTrue(wire > 0 && zero > wire && measure > zero, m);
    assertTrue(m.contains("3 drivetrain constants are still placeholders"), m);
    assertTrue(m.contains("docs/BRING_UP.md"), m);
  }

  @Test
  void simulationDrivesAndStillSaysWhatTheRobotWouldRefuse() {
    Verdict v = DriveGuard.check(Use.DRIVE, List.of(ZERO), false);
    assertTrue(v.allowed());
    assertEquals(List.of("FL_OFFSET_ROT"), v.blocking());
    assertTrue(v.message().startsWith("Simulation drives anyway. On the robot: Numbers will not drive"), v.message());
    assertFalse(v.message().contains("held still"), v.message());
  }

  @Test
  void oneConstantIsSingular() {
    assertTrue(DriveGuard.check(Use.DRIVE, List.of(ZERO), true).message()
        .contains("1 drivetrain constant is still a placeholder"));
  }
}
