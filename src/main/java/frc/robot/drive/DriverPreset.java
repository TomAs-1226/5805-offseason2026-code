package frc.robot.drive;

/**
 * A driver, as the numbers the shared control uses for them. Chosen before a match on
 * {@code /Catalyst/Numbers/Driver/Profile}; choosing one writes its values into the live knobs, which
 * can then be tuned in a session with that driver.
 *
 * <p>A preset describes a driver; it is never the design target. {@link #NEUTRAL} is what runs when
 * nobody chooses, and drives as Numbers did before, plus the smoothing and the hold.
 */
public enum DriverPreset {
  /** Nobody chose: the whole robot, launches at what the carpet allows, a light hold. */
  NEUTRAL(1.0, 10.0, 12.0, 5.0, AssistLevel.LIGHT),

  /**
   * A new driver. Measured on Catalyst X1 on 2026-09-29 (8 minutes, 50 Hz): the stick is at rest or at
   * full for 87% of the time, corrections are reversals, and the turn stick rests 93% of the time the
   * robot moves. For this driver the cap sets the speed, not the stick; a gentler launch and a firmer
   * hold do the modulating they do not.
   */
  NEW_DRIVER(0.7, 6.0, 9.0, 6.0, AssistLevel.LIGHT),

  /** An experienced driver: the whole robot, the least help. Tune with them in one session. */
  VETERAN(1.0, 12.0, 14.0, 4.0, AssistLevel.LIGHT);

  /** The driver's share of top speed, 0 to 1. */
  public final double speedCap;

  /** The hardest launch, m/s^2. Physics Core's traction and tipping limit can only lower it. */
  public final double accelMpsSq;

  /** The hardest stop, m/s^2. */
  public final double decelMpsSq;

  /** The heading hold's gain, rad/s per radian. */
  public final double holdKp;

  /**
   * The assist level this driver starts on. Every preset starts on LIGHT until the bump and trench
   * assists (FULL) have been driven on Numbers; the operator raises it from the pad.
   */
  public final AssistLevel assistLevel;

  DriverPreset(double speedCap, double accelMpsSq, double decelMpsSq, double holdKp, AssistLevel assistLevel) {
    this.speedCap = speedCap;
    this.accelMpsSq = accelMpsSq;
    this.decelMpsSq = decelMpsSq;
    this.holdKp = holdKp;
    this.assistLevel = assistLevel;
  }

  /** The preset called {@code name}, any case, spaces or underscores; {@code fallback} for anything else. */
  public static DriverPreset parse(String name, DriverPreset fallback) {
    if (name == null) {
      return fallback;
    }
    try {
      return valueOf(name.trim().toUpperCase().replace(' ', '_').replace('-', '_'));
    } catch (IllegalArgumentException e) {
      return fallback;
    }
  }
}
