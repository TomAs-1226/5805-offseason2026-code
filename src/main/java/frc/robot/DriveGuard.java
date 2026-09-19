package frc.robot;

import frc.robot.Placeholders.Entry;
import frc.robot.Placeholders.Kind;
import java.util.ArrayList;
import java.util.EnumSet;
import java.util.List;
import java.util.Set;

/**
 * Whether the drivetrain may move, given what is still a placeholder.
 *
 * <p>Deploying unmeasured swerve constants means each wheel has the wrong idea of where straight
 * ahead is, or of which motor is its own, and the robot drives somewhere nobody asked the moment
 * it is enabled. A simulator cannot catch this: it reads the same numbers and cheerfully confirms
 * they agree with themselves. So on a real robot the op modes ask here first and hold the
 * drivetrain still, saying why, when the answer is no.
 *
 * <p>Two uses, because bring-up has to be possible at all:
 *
 * <ul>
 *   <li>{@link Use#DRIVE} - teleop and every autonomous routine. Refused while any drivetrain
 *       placeholder remains: wiring, a wheel zero, or a ratio or wheel radius.
 *   <li>{@link Use#CALIBRATE} - the bring-up modes that move the drivetrain to measure it: wheel
 *       directions, wheel radius, slip current, SysId, the system check's drive test. Refused while
 *       the wiring or a wheel zero is a placeholder, and allowed with unmeasured ratios, because
 *       measuring those is what these modes are for.
 * </ul>
 *
 * <p>Find motor and Zero wheels ask nothing: they are how the wiring and the zeros get settled.
 *
 * <p>This cannot literally block the Driver Station from enabling - nothing in robot code can.
 * What it does is keep the wheels from being commanded, which is the part that would hurt someone.
 */
public final class DriveGuard {
  private DriveGuard() {}

  /** What the drivetrain is about to be asked to do. */
  public enum Use {
    /** Driving: teleop and autonomous. */
    DRIVE(EnumSet.of(Kind.DRIVE_WIRING, Kind.WHEEL_ZERO, Kind.DRIVE_CALIBRATION)),
    /** A bring-up mode that moves the drivetrain to measure it. */
    CALIBRATE(EnumSet.of(Kind.DRIVE_WIRING, Kind.WHEEL_ZERO));

    private final Set<Kind> blockedBy;

    Use(Set<Kind> blockedBy) {
      this.blockedBy = blockedBy;
    }

    /** The kinds of placeholder that refuse this use. */
    public Set<Kind> blockedBy() {
      return EnumSet.copyOf(blockedBy);
    }
  }

  /**
   * The answer.
   *
   * @param allowed whether the drivetrain may be commanded for this use
   * @param blocking the placeholders that refuse it, even in simulation, where they are reported
   *     but do not refuse
   * @param message one line for the Driver Station: what is refused, why, and what to do
   */
  public record Verdict(boolean allowed, List<String> blocking, String message) {}

  /**
   * Decide.
   *
   * @param use what the drivetrain is about to be asked to do
   * @param remaining every placeholder still standing
   * @param realRobot false in simulation, where the constants are the simulator's own and driving
   *     on them is the point
   */
  public static Verdict check(Use use, List<Entry> remaining, boolean realRobot) {
    List<String> blocking = new ArrayList<>();
    Set<Kind> kinds = EnumSet.noneOf(Kind.class);
    for (Entry e : remaining) {
      if (use.blockedBy.contains(e.kind())) {
        blocking.add(e.name());
        kinds.add(e.kind());
      }
    }
    if (blocking.isEmpty()) {
      return new Verdict(true, List.of(), "");
    }
    String what = use == Use.DRIVE ? "Numbers will not drive" : "Numbers will not move the drivetrain for this";
    String message =
        (realRobot ? what : "Simulation drives anyway. On the robot: " + what)
            + ": " + blocking.size()
            + (blocking.size() == 1
                ? " drivetrain constant is still a placeholder ("
                : " drivetrain constants are still placeholders (")
            + String.join(", ", blocking) + "). " + remedy(kinds)
            + (realRobot ? " The drivetrain is held still until then." : "");
    return new Verdict(!realRobot, List.copyOf(blocking), message);
  }

  /** What to do about it, first things first - the order docs/BRING_UP.md takes them in. */
  static String remedy(Set<Kind> kinds) {
    List<String> steps = new ArrayList<>();
    if (kinds.contains(Kind.DRIVE_WIRING)) {
      steps.add("Wire the drivetrain to the CAN plan, check every id with the Find motor mode, then"
          + " replace each wiring() in Constants with the number");
    }
    if (kinds.contains(Kind.WHEEL_ZERO)) {
      steps.add("Zero the wheels (the Zero wheels here mode)");
    }
    if (kinds.contains(Kind.DRIVE_CALIBRATION)) {
      steps.add("Measure the ratios and the wheel radius and replace each calibration() in"
          + " TunerConstants with the measurement");
    }
    return String.join("; ", steps) + " - see docs/BRING_UP.md.";
  }
}
