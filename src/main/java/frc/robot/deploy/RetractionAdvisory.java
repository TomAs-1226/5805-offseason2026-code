package frc.robot.deploy;

/** Diagnoses a loaded, stationary side while retracting. Never changes motion or encoder trust. */
final class RetractionAdvisory {
  static final double MAX_SAMPLE_AGE_SECONDS = .10;
  static final double MAX_SAMPLE_SKEW_SECONDS = .04;
  static final double CONFIRM_SECONDS = .35;
  private static final double POSITION_TOLERANCE_INCHES = .25;
  private final SideTracker leader = new SideTracker();
  private final SideTracker follower = new SideTracker();
  private double lastUpdate = Double.NaN;
  private double mismatchSince = Double.NaN;
  private Result result = new Result(false, false, false, false, "NONE");

  record Side(double inches, double statorAmps, double capturedAt, boolean fresh) {}
  record Result(boolean leaderStalled, boolean followerStalled, boolean sideMismatch,
                boolean samplesFresh, String blocker) {
    boolean stalled() { return leaderStalled || followerStalled; }
  }

  Result update(double now, boolean commanded, double goal, Side left, Side right) {
    boolean validClock = Double.isFinite(now) && (!Double.isFinite(lastUpdate)
        || (now >= lastUpdate && now - lastUpdate <= MAX_SAMPLE_AGE_SECONDS));
    if (!validClock || !commanded || !Double.isFinite(goal)) {
      reset();
      lastUpdate = Double.isFinite(now) ? now : Double.NaN;
      return result;
    }
    lastUpdate = now;
    boolean leftFresh = usable(now, left);
    boolean rightFresh = usable(now, right);
    boolean leftRetracting = leftFresh && left.inches() - goal > POSITION_TOLERANCE_INCHES;
    boolean rightRetracting = rightFresh && right.inches() - goal > POSITION_TOLERANCE_INCHES;
    boolean leftStalled = leader.update(left, leftRetracting);
    boolean rightStalled = follower.update(right, rightRetracting);
    boolean coherent = leftFresh && rightFresh
        && Math.abs(left.capturedAt() - right.capturedAt()) <= MAX_SAMPLE_SKEW_SECONDS;
    boolean mismatch = coherent && (leftRetracting || rightRetracting)
        && Math.abs(left.inches() - right.inches()) > .50;
    double pairedTime = coherent ? Math.min(left.capturedAt(), right.capturedAt()) : Double.NaN;
    if (!mismatch) mismatchSince = Double.NaN;
    else if (!Double.isFinite(mismatchSince)) mismatchSince = pairedTime;
    boolean confirmedMismatch = mismatch && pairedTime - mismatchSince >= CONFIRM_SECONDS;
    String blocker = leftStalled && rightStalled ? "BOTH SIDES STALLED RETRACTING"
        : leftStalled ? "LEADER STALLED RETRACTING"
        : rightStalled ? "FOLLOWER STALLED RETRACTING"
        : confirmedMismatch ? "RETRACTION SIDE MISMATCH"
        : !coherent ? "DEPLOY DATA STALE OR INCOHERENT"
        : "NONE";
    result = new Result(leftStalled, rightStalled, confirmedMismatch, coherent, blocker);
    return result;
  }

  Result result() { return result; }

  static boolean bumpReady(double now, boolean calibrated, boolean homed, Side left, Side right) {
    return calibrated && homed && pairedFresh(now, left, right)
        && plausibleForBump(left.inches()) && plausibleForBump(right.inches());
  }

  static boolean pairedFresh(double now, Side left, Side right) {
    return Double.isFinite(now) && usable(now, left) && usable(now, right)
        && Math.abs(left.capturedAt() - right.capturedAt()) <= MAX_SAMPLE_SKEW_SECONDS;
  }

  private static boolean plausibleForBump(double inches) {
    return inches >= Deploy.MIN_LENGTH_INCHES - .25 && inches <= Deploy.BUMP_READY_LENGTH_INCHES;
  }

  void reset() {
    leader.reset();
    follower.reset();
    lastUpdate = mismatchSince = Double.NaN;
    result = new Result(false, false, false, false, "NONE");
  }

  private static boolean usable(double now, Side side) {
    return side != null && side.fresh() && Double.isFinite(side.inches())
        && Double.isFinite(side.statorAmps()) && Double.isFinite(side.capturedAt())
        && now - side.capturedAt() >= 0 && now - side.capturedAt() <= MAX_SAMPLE_AGE_SECONDS;
  }

  private static final class SideTracker {
    private double previousTime = Double.NaN;
    private double previousPosition = Double.NaN;
    private double loadedSince = Double.NaN;
    private boolean stalled;

    boolean update(Side side, boolean retracting) {
      if (!retracting) { reset(); return false; }
      double dt = side.capturedAt() - previousTime;
      // Repeated cached frames cannot accumulate confirmation time.
      if (dt == 0) return stalled;
      boolean velocityKnown = Double.isFinite(dt) && dt > 0 && dt <= MAX_SAMPLE_AGE_SECONDS;
      double velocity = velocityKnown ? (side.inches() - previousPosition) / dt : Double.NaN;
      previousTime = side.capturedAt();
      previousPosition = side.inches();
      boolean loadedStationary = velocityKnown && Math.abs(velocity) <= .25
          && Math.abs(side.statorAmps()) >= 45;
      if (!loadedStationary) loadedSince = Double.NaN;
      else if (!Double.isFinite(loadedSince)) loadedSince = side.capturedAt();
      stalled = loadedStationary && side.capturedAt() - loadedSince >= CONFIRM_SECONDS;
      return stalled;
    }

    void reset() {
      previousTime = previousPosition = loadedSince = Double.NaN;
      stalled = false;
    }
  }
}
