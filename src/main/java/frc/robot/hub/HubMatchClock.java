package frc.robot.hub;

/** Correct a local smooth match clock using only valid, attached FMS remaining time. */
final class HubMatchClock {
  // FMS reports whole seconds. Keep normal local subsecond timing rather than following its steps.
  private static final double INTEGER_CLOCK_TOLERANCE_SECONDS = 1.05;
  private double offsetSeconds;
  private double lastReportedSeconds = Double.NaN;
  private boolean synchronizedToFms;

  void reset() {
    offsetSeconds = 0; synchronizedToFms = false; lastReportedSeconds = Double.NaN;
  }
  boolean synchronizedToFms() { return synchronizedToFms; }

  double update(double localElapsed, boolean fmsAttached, boolean enabled,
      boolean autonomous, boolean teleop, double remainingSeconds) {
    if (!Double.isFinite(localElapsed) || localElapsed < 0) return Double.NaN;
    double smooth = localElapsed + offsetSeconds;
    double reported = reportedMatchSeconds(fmsAttached, enabled, autonomous, teleop, remainingSeconds);
    if (Double.isFinite(reported) && reported != lastReportedSeconds) {
      lastReportedSeconds = reported;
      synchronizedToFms = true;
      // A reboot/re-enable can rebase the local teleop timer to23 while FMS is already at113.
      // Correct that gross error; the ordinary ±1s FMS quantization must not chatter the shot gate.
      if (Math.abs(smooth - reported) > INTEGER_CLOCK_TOLERANCE_SECONDS) {
        offsetSeconds = reported - localElapsed;
        smooth = reported;
      }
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
