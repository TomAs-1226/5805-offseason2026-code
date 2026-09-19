package frc.robot;

import frc.lib.catalyst.util.MiniJson;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * The two manifests Catalyst Console reads to learn what it may change on this robot and what the
 * buttons do, each a JSON string on one topic.
 *
 * <ul>
 *   <li>{@code /Catalyst/Tunables/.manifest}: an array of {@code {key, name, group, min, max, step,
 *       unit}}, where {@code key} is the full NetworkTables path of a value the robot publishes and
 *       reads back. An on/off entry leaves out {@code min}, {@code max} and {@code step}; the Console
 *       draws a switch for it because the value on the wire is a boolean. The Console shows exactly
 *       what is listed and writes nothing else, so a key belongs here only when the robot honours it.
 *   <li>{@code /Catalyst/Controls/.manifest}: an array of {@code {control, action, controller,
 *       combo}}. Read-only on the Console's side: the robot's wiring, shown to whoever has not driven it.
 * </ul>
 *
 * <p>Pure, so the JSON can be checked without a robot. Publishing is {@link Numbers}'.
 * Ported unchanged from Catalyst X1, plus operator controls: Numbers drives with two pads.
 */
final class ConsoleManifest {
  private ConsoleManifest() {}

  /** One live setting. {@code min}, {@code max} and {@code step} are null for an on/off setting. */
  record Tunable(String key, String name, String group, Double min, Double max, Double step, String unit) {

    /** A number the Console draws as a slider from {@code min} to {@code max} in {@code step}s. */
    static Tunable number(String key, String name, String group, double min, double max, double step,
        String unit) {
      if (!(Double.isFinite(min) && Double.isFinite(max) && min < max)) {
        throw new IllegalArgumentException(key + ": range " + min + " to " + max);
      }
      if (!(Double.isFinite(step) && step > 0)) {
        throw new IllegalArgumentException(key + ": step " + step);
      }
      return new Tunable(key, name, group, min, max, step, unit);
    }

    /** An on/off setting: the value on the wire is a boolean. */
    static Tunable toggle(String key, String name, String group) {
      return new Tunable(key, name, group, null, null, null, null);
    }

    boolean isToggle() {
      return min == null;
    }
  }

  /** One control: {@code combo} only for a chord of several buttons held together. */
  record Control(String control, String action, String controller, boolean combo) {

    static Control driver(String control, String action) {
      return new Control(control, action, "Driver", false);
    }

    static Control operator(String control, String action) {
      return new Control(control, action, "Operator", false);
    }
  }

  /** The tunable manifest, entries in the order given. */
  static String tunables(List<Tunable> entries) {
    List<Map<String, Object>> out = new ArrayList<>();
    for (Tunable t : entries) {
      Map<String, Object> m = new LinkedHashMap<>();
      m.put("key", t.key());
      m.put("name", t.name());
      m.put("group", t.group());
      if (!t.isToggle()) {
        m.put("min", t.min());
        m.put("max", t.max());
        m.put("step", t.step());
        if (t.unit() != null && !t.unit().isBlank()) {
          m.put("unit", t.unit());
        }
      }
      out.add(m);
    }
    return MiniJson.write(out);
  }

  /** The controls manifest, bindings in the order given. */
  static String controls(List<Control> bindings) {
    List<Map<String, Object>> out = new ArrayList<>();
    for (Control c : bindings) {
      Map<String, Object> m = new LinkedHashMap<>();
      m.put("control", c.control());
      m.put("action", c.action());
      m.put("controller", c.controller());
      m.put("combo", c.combo());
      out.add(m);
    }
    return MiniJson.write(out);
  }
}
