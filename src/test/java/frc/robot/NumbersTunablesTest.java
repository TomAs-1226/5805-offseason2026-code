package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.catalyst.util.MiniJson;
import frc.robot.ConsoleManifest.Control;
import frc.robot.ConsoleManifest.Tunable;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import org.junit.jupiter.api.Test;

/** What Numbers tells Catalyst Console it may tune, and what its buttons do. */
class NumbersTunablesTest {

  /** What each number boots at - the value Numbers publishes and drives with until somebody moves it. */
  private static Map<String, Double> bootDefaults() {
    Map<String, Double> d = new HashMap<>();
    d.put(NumbersTunables.DEADBAND, Constants.Driving.DEADBAND);
    d.put(NumbersTunables.TURN_DEADBAND, Constants.Driving.TURN_DEADBAND);
    d.put(NumbersTunables.ACCEL_LIMIT, frc.robot.drive.DriverPreset.NEUTRAL.accelMpsSq);
    d.put(NumbersTunables.DECEL_LIMIT, frc.robot.drive.DriverPreset.NEUTRAL.decelMpsSq);
    d.put(NumbersTunables.HOLD_KP, frc.robot.drive.DriverPreset.NEUTRAL.holdKp);
    d.put(NumbersTunables.FACE_TRAVEL_KP, Constants.Driving.FACE_TRAVEL_KP);
    d.put(NumbersTunables.FACE_TRAVEL_MAX_RATE, Constants.Driving.FACE_TRAVEL_MAX_RATE_RADPS);
    d.put(NumbersTunables.UNJAM_TAP, Constants.Driving.UNJAM_TAP_S);
    d.put(NumbersTunables.FACE_PIVOT_FORWARD, Constants.Driving.FACE_PIVOT_FORWARD_M);
    d.put(NumbersTunables.SPEED_CAP, Constants.Driving.MAX_SPEED);
    d.put(NumbersTunables.RUMBLE_STRENGTH, 1.0);
    d.put(NumbersTunables.FIND_MOTOR_ID, (double) Numbers.FIND_MOTOR_ID_DEFAULT);
    d.put(NumbersTunables.AIM_KP, NumbersTunables.AIM_KP_DEFAULT);
    d.put(NumbersTunables.AIM_MAX_RATE, NumbersTunables.AIM_MAX_RATE_DEFAULT);
    d.put(NumbersTunables.AIM_EXIT_BEHIND, frc.robot.aiming.ShotAim.EXIT_BEHIND_M);
    d.put(frc.robot.shooter.ShooterConfig.MANUAL_SCORE_RPM_KEY, 0.0);
    NumbersTuning.SETTINGS.forEach(setting -> d.put(setting.key(), setting.fallback()));
    return d;
  }

  @Test
  void theManifestIsJsonWithOneEntryPerSetting() {
    Object parsed = MiniJson.read(NumbersTunables.manifest());
    assertTrue(parsed instanceof List<?>);
    assertEquals(NumbersTunables.all().size(), ((List<?>) parsed).size());
  }

  @Test
  void everyKeyIsNumbersOwnAndDeclaredOnce() {
    Set<String> seen = new HashSet<>();
    for (Tunable t : NumbersTunables.all()) {
      assertTrue(t.key().startsWith("/Catalyst/Numbers/"), t.key());
      assertTrue(seen.add(t.key()), "declared twice: " + t.key());
      assertFalse(t.name().isBlank(), t.key());
      assertFalse(t.group().isBlank(), t.key());
    }
    assertFalse(seen.contains(NumbersTunables.CURVE), "a string setting would be drawn as a slider");
  }

  @Test
  void everyNumberBootsInsideTheRangeTheConsoleOffers() {
    Map<String, Double> defaults = bootDefaults();
    for (Tunable t : NumbersTunables.all()) {
      if (t.isToggle()) {
        continue;
      }
      Double boot = defaults.get(t.key());
      assertNotNull(boot, "no boot default recorded for " + t.key());
      assertTrue(boot >= t.min() && boot <= t.max(),
          t.key() + " boots at " + boot + ", outside " + t.min() + " to " + t.max());
      double steps = (boot - t.min()) / t.step();
      assertEquals(Math.round(steps), steps, 1e-6, t.key() + " boots between two steps of its slider");
    }
  }

  @Test
  void everyRumbleEventHasItsOwnSwitch() {
    Set<String> toggles = new HashSet<>();
    for (Tunable t : NumbersTunables.all()) {
      if (t.isToggle()) {
        toggles.add(t.key());
      }
    }
    for (NumbersTunables.Rumble r : NumbersTunables.Rumble.values()) {
      assertTrue(toggles.contains(r.key()), r.key());
      assertTrue(r.key().startsWith(NumbersTunables.RUMBLE), r.key());
    }
  }

  @Test
  void aKnobThatIsNotANumberFallsBackAndAnyOtherIsClamped() {
    assertEquals(0.07, NumbersTunables.knob(Double.NaN, 0.0, 0.3, 0.07), 0.0);
    assertEquals(0.3, NumbersTunables.knob(5.0, 0.0, 0.3, 0.07), 0.0);
    assertEquals(0.0, NumbersTunables.knob(-1.0, 0.0, 0.3, 0.07), 0.0);
    assertEquals(0.1, NumbersTunables.knob(0.1, 0.0, 0.3, 0.07), 0.0);
  }

  @Test
  void rumbleIsScaledByTheStrengthAndFullWhenTheStrengthIsNotANumber() {
    assertEquals(0.5, NumbersTunables.rumble(1.0, 0.5), 1e-12);
    assertEquals(1.0, NumbersTunables.rumble(1.0, Double.NaN), 0.0);
    assertEquals(0.0, NumbersTunables.rumble(-0.5, 1.0), 0.0);
  }

  @Test
  void theControlsAreOnePadListedOnce() {
    List<Control> bindings = NumbersControls.bindings();
    Set<String> seen = new HashSet<>();
    Set<String> chords = new HashSet<>();
    for (Control c : bindings) {
      assertTrue(seen.add(c.controller() + "/" + c.control()), "listed twice: " + c.control());
      if (c.combo()) chords.add(c.control());
    }
    assertEquals(Set.of("LT + right-stick click", "LT + left-stick click"), chords,
        "only the two deliberate held-intake reach adjustments are chords");
    // The driver's own sheet, 2026-10-07: one driver, an Xbox-style pad, no operator.
    for (Control c : bindings) {
      assertEquals("Driver", c.controller(), "there is no operator: " + c.control());
    }
    assertTrue(seen.contains("Driver/RT"), "shoot");
    assertTrue(seen.contains("Driver/LT"), "intake");
    assertTrue(seen.contains("Driver/LB"), "intake and face");
    assertTrue(seen.contains("Driver/RB"), "overdrive");
    assertTrue(seen.contains("Driver/A"), "defend mode");
    assertTrue(seen.contains("Driver/B"), "unjam");
    assertTrue(seen.contains("Driver/X"), "X-brake");
    assertTrue(seen.contains("Driver/View"), "reset heading");
    assertTrue(seen.contains("Driver/D-pad right"), "force shot");
    assertTrue(seen.contains("Driver/D-pad left"), "eject");
    assertTrue(seen.contains("Driver/D-pad up"), "retract the intake");
    assertTrue(seen.contains("Driver/Y"), "explicit held shuttle independent of RT's zone choice");
    assertEquals(16, bindings.size(), "two sticks, twelve driver buttons, and two intake reach chords");
    for (Control c : bindings) {
      String action = c.action().toLowerCase();
      // Not buttons any more: letting go is the stop, and the limit and the help level are set in code.
      assertFalse(action.startsWith("stop") || action.contains("speed limit") || action.contains("assist level")
          || action.contains("home the hood") || action.contains("won auto") || action.contains("lost auto"),
          "not a button: " + c.action());
    }
    Object parsed = MiniJson.read(NumbersControls.manifest());
    assertEquals(bindings.size(), ((List<?>) parsed).size());
  }
}
