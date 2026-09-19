package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;

import frc.lib.catalyst.util.MiniJson;
import frc.robot.ConsoleManifest.Control;
import frc.robot.ConsoleManifest.Tunable;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.Test;

/** The JSON Catalyst Console reads to learn what it may tune and what the buttons do. */
class ConsoleManifestTest {

  @SuppressWarnings("unchecked")
  private static List<Map<String, Object>> parse(String json) {
    return (List<Map<String, Object>>) MiniJson.read(json);
  }

  @Test
  void aNumberCarriesItsRangeAndASwitchDoesNot() {
    List<Map<String, Object>> out = parse(ConsoleManifest.tunables(List.of(
        Tunable.number("/Catalyst/Numbers/Driver/Deadband", "Deadband", "Driver feel", 0.0, 0.3, 0.005, "m"),
        Tunable.toggle("/Catalyst/Numbers/Rumble/Shooting", "Buzz when shooting", "Rumble"))));

    assertEquals(2, out.size());
    Map<String, Object> number = out.get(0);
    assertEquals("/Catalyst/Numbers/Driver/Deadband", number.get("key"));
    assertEquals("Deadband", number.get("name"));
    assertEquals("Driver feel", number.get("group"));
    assertEquals(0.0, (Double) number.get("min"), 1e-12);
    assertEquals(0.3, (Double) number.get("max"), 1e-12);
    assertEquals(0.005, (Double) number.get("step"), 1e-12);
    assertEquals("m", number.get("unit"));

    Map<String, Object> toggle = out.get(1);
    assertEquals("/Catalyst/Numbers/Rumble/Shooting", toggle.get("key"));
    assertEquals(List.of("key", "name", "group"), List.copyOf(toggle.keySet()),
        "an on/off setting leaves out min, max, step and unit");
  }

  @Test
  void aNumberWithNoUnitHasNoUnitKey() {
    Map<String, Object> entry = parse(ConsoleManifest.tunables(List.of(
        Tunable.number("/k", "K", "G", 0, 1, 0.005, null)))).get(0);
    assertFalse(entry.containsKey("unit"));
    assertEquals(0.005, (Double) entry.get("step"), 1e-12);
  }

  @Test
  void textSurvivesTheRoundTrip() {
    String name = "Snap to 90\u00b0 \"now\" \\ please";
    Map<String, Object> entry = parse(ConsoleManifest.tunables(List.of(
        Tunable.number("/k", name, "G", 0, 1, 0.1, "rad/s\u00b2")))).get(0);
    assertEquals(name, entry.get("name"));
    assertEquals("rad/s\u00b2", entry.get("unit"));
  }

  @Test
  void aRangeThatCannotBeDrawnIsRefused() {
    assertThrows(IllegalArgumentException.class, () -> Tunable.number("/k", "K", "G", 1, 1, 0.1, null));
    assertThrows(IllegalArgumentException.class, () -> Tunable.number("/k", "K", "G", 2, 1, 0.1, null));
    assertThrows(IllegalArgumentException.class, () -> Tunable.number("/k", "K", "G", 0, 1, 0, null));
    assertThrows(IllegalArgumentException.class, () -> Tunable.number("/k", "K", "G", 0, Double.NaN, 0.1, null));
  }

  @Test
  void aControlCarriesItsControllerAndWhetherItIsAChord() {
    List<Map<String, Object>> out = parse(ConsoleManifest.controls(List.of(
        Control.driver("Square", "Snap"),
        new Control("L1 + Options", "Re-home", "Operator", true))));
    assertEquals(Map.of("control", "Square", "action", "Snap", "controller", "Driver", "combo", false),
        out.get(0));
    assertEquals(Boolean.TRUE, out.get(1).get("combo"));
    assertEquals("Operator", out.get(1).get("controller"));
  }
}
