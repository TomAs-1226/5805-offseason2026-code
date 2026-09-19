package frc.robot;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * The constants nobody has measured yet, by name, each with what it holds back.
 *
 * <p>A placeholder that looks like a measurement is how a robot drives sideways on a competition
 * field: 581's CANcoder offsets would have pointed every one of Numbers' wheels somewhere else, and
 * nothing would have said so. So a constant that is a guess says it is one, here, and the robot
 * publishes the list ({@code /Catalyst/Numbers/Placeholders}) and raises an alert while any remain.
 *
 * <p>The {@link Kind} decides what a placeholder stops. {@link DriveGuard} reads it: a drivetrain
 * id that is still a plan, or a wheel that has never been zeroed, keeps the drivetrain still for
 * everything except the bring-up modes that exist to settle them; a swerve ratio that has not been
 * measured keeps it out of teleop and autonomous, but not out of the modes that measure it.
 *
 * <p>Pure and thread-safe, so the registry and the guard can be tested without a robot. {@link
 * Constants} holds the robot's one instance.
 */
public final class Placeholders {

  /** What a placeholder holds back. */
  public enum Kind {
    /** A drivetrain CAN id or bus that is still the wiring plan, not the wiring. */
    DRIVE_WIRING("drivetrain CAN id or bus not confirmed on the robot"),
    /** A CANcoder offset: which way is straight ahead. Settled by zeroing the wheels. */
    WHEEL_ZERO("wheel not zeroed"),
    /** A swerve constant that decides speed and distance: a ratio, the wheel radius. */
    DRIVE_CALIBRATION("swerve constant not measured"),
    /** Anything else. Reported, and holds nothing back. */
    OTHER("not measured");

    private final String meaning;

    Kind(String meaning) {
      this.meaning = meaning;
    }

    /** What a placeholder of this kind means, in words for the Driver Station. */
    public String meaning() {
      return meaning;
    }
  }

  /** One unmeasured constant. */
  public record Entry(String name, Kind kind) {}

  private final Map<String, Kind> entries = new LinkedHashMap<>();

  /**
   * Record {@code name} as a placeholder of {@code kind} and hand back {@code value} unchanged, so a
   * constant reads {@code FL_DRIVE = mark(Kind.DRIVE_WIRING, "FL_DRIVE", 3)}.
   *
   * @throws IllegalArgumentException if {@code name} was already marked: two constants sharing a
   *     name would make one of them impossible to resolve
   */
  public synchronized <T> T mark(Kind kind, String name, T value) {
    if (name == null || name.isBlank()) {
      throw new IllegalArgumentException("a placeholder needs a name");
    }
    if (entries.putIfAbsent(name, kind) != null) {
      throw new IllegalArgumentException("placeholder " + name + " declared twice");
    }
    return value;
  }

  /**
   * The constant is measured now - a setup mode wrote it to the device and stored it. Returns
   * whether it was a placeholder.
   */
  public synchronized boolean resolve(String name) {
    return entries.remove(name) != null;
  }

  /** Whether {@code name} still holds its placeholder value. */
  public synchronized boolean contains(String name) {
    return entries.containsKey(name);
  }

  /** Every placeholder still standing, in declaration order. */
  public synchronized List<Entry> all() {
    List<Entry> out = new ArrayList<>(entries.size());
    entries.forEach((name, kind) -> out.add(new Entry(name, kind)));
    return out;
  }

  /** The names of every placeholder still standing, in declaration order. */
  public synchronized List<String> names() {
    return List.copyOf(entries.keySet());
  }

  /** The placeholders of {@code kind} still standing. */
  public synchronized List<String> namesOf(Kind kind) {
    List<String> out = new ArrayList<>();
    entries.forEach((name, k) -> {
      if (k == kind) {
        out.add(name);
      }
    });
    return out;
  }

  /** How many placeholders are still standing. */
  public synchronized int size() {
    return entries.size();
  }
}
