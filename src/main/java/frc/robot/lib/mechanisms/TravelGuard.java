package frc.robot.lib.mechanisms;

/**
 * What keeps a mechanism with two hard ends and no absolute sensor from being driven through either
 * of them - the intake's rack, which breaks if it is over-extended or over-retracted, and the hood.
 * It is how team 5805's 2026 robot (Leviticus) ran its hood and its intake pivot, taken apart into
 * three things that can each be tested without a robot:
 *
 * <ul>
 *   <li>{@link #bootZero} - where the mechanism is when the robot starts. Leviticus never homed: its
 *       mechanisms rest on a stop, and the code zeroed there at boot. Same here, with one addition: a
 *       motor controller that stayed powered through a code restart still has its count, and that
 *       count is kept rather than replaced with an assumption.
 *   <li>{@link HandTravel} - how far it is from one end to the other, measured once by a person
 *       moving the mechanism by hand with the motors off. No motor ever pushes on an end to find it.
 *   <li>{@link StallCutout} - the motor pushing and nothing moving. Whatever the reason - a wrong
 *       zero, a jam, a stop that is not where the numbers say - the answer is to stop pushing.
 *   <li>{@link Retry} - and then to try again, later and later. Stopping for good would let one ball
 *       wedged for a moment cost the mechanism for the match; trying again at once would hammer a
 *       stop.
 * </ul>
 *
 * Pure: no hardware, no clock of its own.
 */
public final class TravelGuard {
  private TravelGuard() {}

  /** What to do with the encoder's reading when the robot starts. */
  public enum Boot {
    /** The reading means nothing (the controller has just powered up): the mechanism is at rest. */
    SEED_AT_REST,
    /** The reading is a position inside the travel: the controller kept its count, and it stands. */
    KEEP_COUNT
  }

  /**
   * The start-up rule. A motor controller that has just powered up counts from about zero, which is
   * outside the travel of a mechanism whose rest position is not zero; one that kept its power through
   * a restart of the robot code still reads wherever the mechanism is. So a reading inside the travel
   * (with {@code slack} either side) is kept, and anything else is taken as "just powered up, and
   * resting on its stop".
   *
   * <p>The second case is the assumption the drive team chose: the robot is switched on with the
   * intake stowed and the hood down. The first case is what protects it from a restart mid-match with
   * the intake out, where assuming "stowed" would send the next extension a whole travel too far.
   *
   * @param reading the encoder's reading, in the mechanism's units
   * @param rest the position of the end the mechanism rests on
   * @param far the position of the other end
   * @param slack how far outside the two ends a reading may be and still count as inside
   */
  public static Boot bootZero(double reading, double rest, double far, double slack) {
    if (!Double.isFinite(reading)) {
      return Boot.SEED_AT_REST;
    }
    double low = Math.min(rest, far) - Math.abs(slack);
    double high = Math.max(rest, far) + Math.abs(slack);
    return reading >= low && reading <= high ? Boot.KEEP_COUNT : Boot.SEED_AT_REST;
  }

  /**
   * The two ends of a mechanism, found by a person moving it by hand: the lowest and the highest
   * reading seen. Which end is touched first does not matter, and going back and forth costs nothing.
   */
  public static final class HandTravel {
    /** Where the mechanism was when the measuring began, relative to the two ends it then found. */
    public enum Start {
      /** At the low-count end: moving it away from there made the count go up. */
      LOW_END,
      /** At the high-count end: moving it away from there made the count go down. */
      HIGH_END,
      /** Somewhere between, or not moved: the start says nothing about which way the count runs. */
      BETWEEN
    }

    private double min = Double.NaN;
    private double max = Double.NaN;
    private double first = Double.NaN;
    private int samples;

    /** One reading, in any consistent unit; a reading that is not a number is ignored. */
    public void add(double reading) {
      if (!Double.isFinite(reading)) {
        return;
      }
      if (samples == 0) {
        first = reading;
      }
      min = samples == 0 ? reading : Math.min(min, reading);
      max = samples == 0 ? reading : Math.max(max, reading);
      samples++;
    }

    /**
     * Which end it started on, if either: within a tenth of the travel of one. A mechanism that is
     * known to have started at rest tells, by this, which way its count runs - and so whether its
     * motor is the right way round - without the motor ever having been driven.
     */
    public Start start() {
      double f = startFraction();
      if (Double.isNaN(f)) {
        return Start.BETWEEN;
      }
      return f <= 0.1 ? Start.LOW_END : f >= 0.9 ? Start.HIGH_END : Start.BETWEEN;
    }

    /**
     * Where it started between the two ends it found: 0 at the low-count end, 1 at the high one; NaN
     * before it has been moved. Two encoders on one mechanism started at the same place, so their
     * fractions agree - unless one of them counts the other way, when one reads f and the other 1 - f.
     */
    public double startFraction() {
      double t = travel();
      return samples < 2 || !(t > 0.0) ? Double.NaN : (first - min) / t;
    }

    /** The lowest reading seen; NaN before the first. */
    public double min() {
      return min;
    }

    /** The highest reading seen; NaN before the first. */
    public double max() {
      return max;
    }

    /** End to end, in the readings' unit; 0 before the first reading. */
    public double travel() {
      return samples == 0 ? 0.0 : max - min;
    }

    public int samples() {
      return samples;
    }

    /**
     * Whether this looks like a mechanism moved end to end, and not one that was nudged or never
     * touched: the travel is between {@code least} and {@code most}.
     */
    public boolean plausible(double least, double most) {
      double t = travel();
      return samples > 1 && t >= least && t <= most;
    }
  }

  /**
   * Trips when a motor has been pushing with nothing moving for {@code confirmSeconds}: it is asked
   * to move, the current is at least {@code minCurrentAmps}, and the speed is under {@code maxSpeed}.
   * Leviticus's hood and intake pivot both had one (a few amps, a few RPM, 80 ms).
   */
  public static final class StallCutout {
    private final double maxSpeed;
    private final double minCurrentAmps;
    private final double confirmSeconds;
    private double since = Double.NaN;

    /**
     * @param maxSpeed at or under this speed (the mechanism's units per second) it is not moving
     * @param minCurrentAmps at or over this stator current it is pushing
     * @param confirmSeconds how long both must hold; a launch from rest passes through both briefly
     */
    public StallCutout(double maxSpeed, double minCurrentAmps, double confirmSeconds) {
      this.maxSpeed = Math.abs(maxSpeed);
      this.minCurrentAmps = Math.abs(minCurrentAmps);
      this.confirmSeconds = Math.max(0.0, confirmSeconds);
    }

    /**
     * One loop.
     *
     * @param now seconds, any clock that only goes forward
     * @param pushing the mechanism is being asked to move (it is short of its goal)
     * @param speed its measured speed, either sign
     * @param currentAmps its stator current, either sign
     * @return true on the loop the stall is confirmed, and on every loop it stays stalled after
     */
    public boolean update(double now, boolean pushing, double speed, double currentAmps) {
      boolean stalled = pushing && Double.isFinite(speed) && Double.isFinite(currentAmps)
          && Math.abs(speed) <= maxSpeed && Math.abs(currentAmps) >= minCurrentAmps;
      if (!stalled || !Double.isFinite(now)) {
        since = Double.NaN;
        return false;
      }
      if (Double.isNaN(since)) {
        since = now;
      }
      return now - since >= confirmSeconds;
    }

    /** Forget a stall in progress. */
    public void reset() {
      since = Double.NaN;
    }
  }

  /**
   * After a stall: hold, then try again, each hold twice as long as the last. A mechanism that met
   * something for a moment is back after {@code firstHoldSeconds}; one pushing on a stop that is not
   * where the numbers say touches it a handful of times in a match instead of leaning on it.
   * A move that arrives clears the count.
   */
  public static final class Retry {
    private final double firstHoldSeconds;
    private final double longestHoldSeconds;
    private int stalls;
    private double holdUntil = Double.NaN;

    public Retry(double firstHoldSeconds, double longestHoldSeconds) {
      this.firstHoldSeconds = Math.max(0.0, firstHoldSeconds);
      this.longestHoldSeconds = Math.max(this.firstHoldSeconds, longestHoldSeconds);
    }

    /** A stall, now: hold from here for the next wait. */
    public void stalled(double now) {
      stalls++;
      double hold = firstHoldSeconds * Math.pow(2.0, Math.min(stalls - 1, 30));
      holdUntil = now + Math.min(hold, longestHoldSeconds);
    }

    /** Whether the mechanism is still to be held where it stalled. */
    public boolean holding(double now) {
      return Double.isFinite(holdUntil) && now < holdUntil;
    }

    /** The move arrived: the next stall is a first one again. */
    public void arrived() {
      stalls = 0;
      holdUntil = Double.NaN;
    }

    /** A new zero, or a person has looked: nothing is held and nothing is counted. */
    public void reset() {
      arrived();
    }

    /** Stalls in a row since the last move that arrived. */
    public int stalls() {
      return stalls;
    }
  }
}
