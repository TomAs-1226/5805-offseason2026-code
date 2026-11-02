package frc.robot.hub;

/** Smooth match-time estimate; only fresh consistent FMS observations can authorize a timing veto. */
final class HubMatchClock {
  private static final double INTEGER_CLOCK_TOLERANCE_SECONDS = 1.05;
  static final double MAX_UNCHANGED_SECONDS = 1.5;
  private double offsetSeconds;
  private boolean hasAnchor;
  private double lastReportedSeconds = Double.NaN;
  private double lastReportLocalSeconds = Double.NaN;
  // The FIRST cumulative anchor survives faults and reconnects until the explicit period reset.
  // Rebasing it on each fault lets an accelerated countdown keep requalifying short good windows.
  private double sequenceReportedSeconds = Double.NaN;
  private double sequenceLocalSeconds = Double.NaN;
  private int sequenceSamples;
  private boolean recovering;
  private boolean reliable;
  private String reason = "NO FMS CLOCK";

  void reset() {
    offsetSeconds = 0; hasAnchor = false; recovering = false;
    sequenceReportedSeconds = sequenceLocalSeconds = Double.NaN;
    clearSequence("NO FMS CLOCK");
  }
  boolean synchronizedToFms() { return reliable; }
  String reason() { return reason; }

  private void clearSequence(String reason) {
    lastReportedSeconds = lastReportLocalSeconds = Double.NaN;
    sequenceSamples = 0;
    reliable = false;
    this.reason = reason;
  }

  double update(double localElapsed, boolean fmsAttached, boolean enabled,
      boolean autonomous, boolean teleop, double remainingSeconds) {
    if (!Double.isFinite(localElapsed) || localElapsed < 0) {
      recovering = true;
      clearSequence("INVALID LOCAL CLOCK");
      return Double.NaN;
    }
    double smooth = localElapsed + offsetSeconds;
    double reported = reportedMatchSeconds(fmsAttached, enabled, autonomous, teleop, remainingSeconds);
    if (!Double.isFinite(reported)) {
      recovering = true;
      clearSequence(!fmsAttached ? "FMS OR DS DISCONNECTED" : !enabled ? "DISABLED" : "INVALID FMS CLOCK");
      return smooth;
    }
    if (!Double.isFinite(lastReportedSeconds)) {
      lastReportedSeconds = reported;
      lastReportLocalSeconds = localElapsed;
      if (!hasAnchor) {
        sequenceReportedSeconds = reported;
        sequenceLocalSeconds = localElapsed;
        if (Math.abs(smooth - reported) > INTEGER_CLOCK_TOLERANCE_SECONDS) {
          offsetSeconds = reported - localElapsed;
          smooth = reported;
        }
        hasAnchor = true;
      }
      boolean cumulativeConsistent = Math.abs((reported - sequenceReportedSeconds)
          - (localElapsed - sequenceLocalSeconds)) <= INTEGER_CLOCK_TOLERANCE_SECONDS;
      sequenceSamples = cumulativeConsistent ? 1 : 0;
      reliable = false;
      reason = cumulativeConsistent ? "WAITING FOR ADVANCING FMS CLOCK" : "INCONSISTENT FMS CLOCK";
      return smooth;
    }
    double age = localElapsed - lastReportLocalSeconds;
    if (reported == lastReportedSeconds) {
      if (!Double.isFinite(age) || age < 0 || age > MAX_UNCHANGED_SECONDS) {
        reliable = false;
        recovering = true;
        sequenceSamples = 0;
        reason = age < 0 ? "LOCAL CLOCK REWOUND" : "STALE FMS CLOCK";
      }
      return smooth; // A retained integer must never repeatedly rewind the smooth estimate.
    }
    double advance = reported - lastReportedSeconds;
    double cumulativeAdvance = reported - sequenceReportedSeconds;
    double cumulativeElapsed = localElapsed - sequenceLocalSeconds;
    boolean consistent = age > 0 && advance > 0
        && Math.abs(advance - age) <= INTEGER_CLOCK_TOLERANCE_SECONDS
        && cumulativeElapsed > 0 && cumulativeAdvance > 0
        && Math.abs(cumulativeAdvance - cumulativeElapsed) <= INTEGER_CLOCK_TOLERANCE_SECONDS;
    lastReportedSeconds = reported;
    lastReportLocalSeconds = localElapsed;
    if (consistent) {
      sequenceSamples++;
      reliable = sequenceSamples >= (recovering ? 3 : 2);
      reason = reliable ? "FRESH CONSISTENT FMS CLOCK" : "RECOVERING FMS CLOCK";
      if (reliable) recovering = false;
    } else {
      reliable = false;
      recovering = true;
      sequenceSamples = 0;
      reason = "INCONSISTENT FMS CLOCK";
    }
    // A bad packet cannot move the clock or impose a hold. Recovery must agree with the FIRST
    // cumulative epoch; an unreconciled offset stays permissive until the explicit period reset.
    if (reliable && Math.abs(smooth - reported) > INTEGER_CLOCK_TOLERANCE_SECONDS) {
      offsetSeconds = reported - localElapsed;
      smooth = reported;
    }
    return smooth;
  }

  static double reportedMatchSeconds(boolean fmsAttached, boolean enabled,
      boolean autonomous, boolean teleop, double remainingSeconds) {
    if (!fmsAttached || !enabled || autonomous == teleop
        || !Double.isFinite(remainingSeconds) || remainingSeconds < 0) return Double.NaN;
    double periodDuration = autonomous ? 20.0 : 140.0;
    if (remainingSeconds > periodDuration) return Double.NaN;
    return (autonomous ? 0.0 : FmsUtil.MATCH_TIME_AT_TELEOP_START)
        + periodDuration - remainingSeconds;
  }
}
