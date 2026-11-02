package frc.robot.managers;

/** One continuous inward stroke at the saved reference pace, with active-shot-time pausing. */
final class ScoreAgitation {
  static final double INWARD_SPEED_MULTIPLIER = .85;
  enum Phase { INWARD, COMPLETE }
  private final double start, end, duration, speed;
  private Phase phase;
  private double elapsed;

  ScoreAgitation(double start, double end, double referenceSeconds) {
    if (!Double.isFinite(start) || !Double.isFinite(end) || start < end)
      throw new IllegalArgumentException("finite ordered agitation endpoints required");
    this.start = start;
    this.end = end;
    double span = start - end;
    boolean moving = span > .10 && Double.isFinite(referenceSeconds) && referenceSeconds > 0;
    speed = moving ? span / referenceSeconds * INWARD_SPEED_MULTIPLIER : 0;
    duration = moving ? referenceSeconds / INWARD_SPEED_MULTIPLIER : 0;
    phase = moving ? Phase.INWARD : Phase.COMPLETE;
  }

  double update(double activeDeltaSeconds, double left, double right, boolean trusted) {
    if (phase == Phase.COMPLETE) return end;
    elapsed += Double.isFinite(activeDeltaSeconds) ? Math.max(0, activeDeltaSeconds) : 0;
    // No outward reset or midpoint wait needs encoder confirmation. Deploy retains the paired
    // travel, current and stall guards that constrain actual actuator motion.
    if (elapsed >= duration) {
      phase = Phase.COMPLETE;
      return end;
    }
    return Math.max(end, start - speed * elapsed);
  }

  Phase phase() { return phase; }
  boolean complete() { return phase == Phase.COMPLETE; }
  // Retain the existing telemetry surface; this profile never reopens or skips a second pass.
  boolean reopened() { return false; }
  String skippedReason() { return ""; }
  double targetSpeedInchesPerSecond() { return phase == Phase.INWARD ? speed : 0; }
}
