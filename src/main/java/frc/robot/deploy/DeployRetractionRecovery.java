package frc.robot.deploy;

/** Small paired release, preserving the original stow request and a finite retry budget. */
final class DeployRetractionRecovery {
  static final double RELEASE_SECONDS = .12;
  static final double SETTLE_SECONDS = .08;
  static final double RETRY_SECONDS = .35;
  static final int MAX_ATTEMPTS = 2;
  private enum Phase { NORMAL, RELEASE, SETTLE, RETRY }
  record Result(boolean override, boolean neutral, double goalInches, int attempts, String state) {}
  private Phase phase = Phase.NORMAL;
  private int attempts;
  private double phaseAt = Double.NaN;
  private double lastNow = Double.NaN;
  private double releaseGoal;
  private boolean proactiveConsidered;
  private Boolean lastAutoMode;

  Result update(double now, boolean allowed, boolean proactiveAuto, boolean confirmedStall,
      double ceiling, RetractionAdvisory.Side left, RetractionAdvisory.Side right) {
    if (!allowed) { reset(); return result(false, false, "INACTIVE"); }
    if (lastAutoMode != null && lastAutoMode != proactiveAuto) reset();
    lastAutoMode = proactiveAuto;
    boolean clock = Double.isFinite(now) && (!Double.isFinite(lastNow)
        || now >= lastNow && now - lastNow <= .10);
    lastNow = Double.isFinite(now) ? now : Double.NaN;
    boolean fresh = valid(now, left) && valid(now, right)
        && Math.abs(left.capturedAt() - right.capturedAt()) <= .04;
    boolean paired = fresh && Math.abs(left.inches() - right.inches()) <= .10;
    if (!clock || !fresh || !paired) {
      if (phase == Phase.RELEASE || phase == Phase.SETTLE) {
        phase = Phase.SETTLE;
        phaseAt = Double.NaN; // A new coherent frame must begin a full neutral settle.
        return result(true, true, "WAITING FOR COHERENT PAIRED DATA");
      }
      return result(false, false, !paired && fresh ? "SIDE MISMATCH: RELEASE BLOCKED" : "DATA: RELEASE BLOCKED");
    }
    if (phase == Phase.RELEASE) {
      if (Math.max(left.inches(), right.inches()) <= 10.5
          || releaseGoal - Math.min(left.inches(), right.inches()) > .20 + 1e-9) {
        phase = Phase.SETTLE;
        phaseAt = now;
        return result(true, true, "POSITION CHANGED: SETTLE");
      }
      if (now - phaseAt < RELEASE_SECONDS) return result(true, false, "RELEASE");
      phase = Phase.SETTLE;
      phaseAt = now;
    }
    if (phase == Phase.SETTLE) {
      if (!Double.isFinite(phaseAt)) phaseAt = now;
      if (now - phaseAt < SETTLE_SECONDS) return result(true, true, "SETTLE");
      phase = Phase.RETRY;
      phaseAt = now;
      return result(false, false, "RETRY STOW");
    }
    if (phase == Phase.RETRY) {
      if (now - phaseAt < RETRY_SECONDS) return result(false, false, "RETRY STOW");
      phase = Phase.NORMAL;
    }
    boolean proactive = proactiveAuto && !proactiveConsidered;
    proactiveConsidered |= proactiveAuto;
    // Never relinquish already-established partial bump clearance to attempt a release.
    if (Math.max(left.inches(), right.inches()) <= 10.5) return result(false, false, "BUMP CLEAR: STOW ONLY");
    boolean retracting = Math.min(left.inches(), right.inches()) > Deploy.STOW_LENGTH_INCHES + .25;
    if (!(proactive || confirmedStall) || !retracting) return result(false, false, "NORMAL STOW");
    if (attempts >= MAX_ATTEMPTS) return result(false, false, "RELEASE BUDGET EXHAUSTED");
    // Same target moves both sides out .10..20 inches, never inches of desync correction.
    double target = Math.max(left.inches(), right.inches()) + .10;
    if (!Double.isFinite(ceiling) || target > ceiling
        || target - Math.min(left.inches(), right.inches()) > .20 + 1e-9) {
      return result(false, false, "OUTWARD HEADROOM: RELEASE BLOCKED");
    }
    releaseGoal = target;
    attempts++;
    phase = Phase.RELEASE;
    phaseAt = now;
    return result(true, false, "RELEASE");
  }

  private static boolean valid(double now, RetractionAdvisory.Side side) {
    return side != null && side.fresh() && Double.isFinite(now) && Double.isFinite(side.inches())
        && side.inches() >= Deploy.STOW_LENGTH_INCHES && side.inches() <= Deploy.MAX_OPERATIONAL_LENGTH_INCHES
        && Double.isFinite(side.statorAmps()) && Double.isFinite(side.capturedAt())
        && now - side.capturedAt() >= 0 && now - side.capturedAt() <= .10;
  }

  private Result result(boolean override, boolean neutral, String state) {
    return new Result(override, neutral, releaseGoal, attempts, state);
  }

  void reset() {
    phase = Phase.NORMAL;
    attempts = 0;
    phaseAt = lastNow = Double.NaN;
    releaseGoal = 0;
    proactiveConsidered = false;
    lastAutoMode = null;
  }
}
