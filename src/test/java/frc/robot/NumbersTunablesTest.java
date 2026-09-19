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
    d.put(NumbersTunables.SPEED_CAP, Constants.Driving.MAX_SPEED);
    d.put(NumbersTunables.RUMBLE_STRENGTH, 1.0);
    d.put(NumbersTunables.FIND_MOTOR_ID, (double) Numbers.FIND_MOTOR_ID_DEFAULT);
    d.put(NumbersTunables.AIM_KP, NumbersTunables.AIM_KP_DEFAULT);
    d.put(NumbersTunables.AIM_MAX_RATE, NumbersTunables.AIM_MAX_RATE_DEFAULT);
    d.put(NumbersTunables.AIM_EXIT_BEHIND, frc.robot.aiming.ShotAim.EXIT_BEHIND_M);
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
  void theControlsAre581sTwoPadsListedOnce() {
    List<Control> bindings = NumbersControls.bindings();
    Set<String> seen = new HashSet<>();
    for (Control c : bindings) {
      assertTrue(seen.add(c.controller() + "/" + c.control()), "listed twice: " + c.control());
      assertFalse(c.combo(), "581's bindings have no chords");
    }
    assertTrue(seen.contains("Driver/Right trigger"));
    assertTrue(seen.contains("Driver/Left trigger"));
    assertTrue(seen.contains("Operator/Y"));
    assertTrue(seen.contains("Operator/X"));
    assertTrue(seen.contains("Driver/Right bumper"), "overdrive");
    assertTrue(seen.contains("Operator/Left bumper"), "581's intake priority");
    Object parsed = MiniJson.read(NumbersControls.manifest());
    assertEquals(bindings.size(), ((List<?>) parsed).size());
  }
}
