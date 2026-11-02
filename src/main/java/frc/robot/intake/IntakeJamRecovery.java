package frc.robot.intake;

/** Bounded motor-stall recovery during continuously requested collection only. */
final class IntakeJamRecovery {
  enum Phase { COLLECTING, STOPPING, REVERSING, SETTLING, LOCKED }

  private static final double MAX_REQUEST_GAP_SECONDS = .25;
  private static final double STARTUP_GRACE_SECONDS = .25;
  private static final double STALL_CONFIRM_SECONDS = .20;
  private static final double STOP_SECONDS = .12;
  private static final double REVERSE_SECONDS = .20;
  private static final double SETTLE_SECONDS = .08;
  private static final int MAX_ATTEMPTS = 3;
  private Phase phase = Phase.COLLECTING;
  private int attempts;
  private double lastRequest = Double.NaN;
  private double phaseStarted = Double.NaN;
  private double stallStarted = Double.NaN;

  double voltage(double now, boolean enabled, double collectionVolts,
      double velocityRps, double statorAmps, boolean fresh) {
    if (!enabled) {
      reset();
      return 0.0;
    }
    // Only an explicit mode release/disable/reset rearms the retry budget. Losing observations
    // or request timing cannot turn a continuously held collection into unlimited reverse pulses.
    if (phase == Phase.LOCKED) return 0.0;
    if (!Double.isFinite(now)) {
      interruptToSettle(Double.NaN);
      lastRequest = Double.NaN;
      return 0.0;
    }
    if (Double.isFinite(lastRequest) && (now < lastRequest
        || now - lastRequest > MAX_REQUEST_GAP_SECONDS)) {
      interruptToSettle(now);
      lastRequest = now;
      return 0.0;
    }
    if (!Double.isFinite(phaseStarted)) {
      phaseStarted = now;
      if (phase == Phase.SETTLING) {
        lastRequest = now;
        return 0.0;
      }
    }
    lastRequest = now;
    boolean usable = fresh && Double.isFinite(velocityRps) && Double.isFinite(statorAmps);
    if (!usable) {
      stallStarted = Double.NaN;
      if (phase != Phase.COLLECTING) {
        if (phase != Phase.SETTLING) interruptToSettle(now);
        return 0.0;
      }
    }
    double base = Double.isFinite(collectionVolts)
        ? Math.clamp(collectionVolts, Intake.MIN_COLLECTION_VOLTS, Intake.MAX_COLLECTION_VOLTS)
        : Intake.DEFAULT_COLLECTION_VOLTS;
    switch (phase) {
      case STOPPING -> {
        if (now - phaseStarted < STOP_SECONDS) return 0.0;
        phase = Phase.REVERSING;
        phaseStarted = now;
        return -4.0;
      }
      case REVERSING -> {
        if (now - phaseStarted < REVERSE_SECONDS) return -4.0;
        phase = Phase.SETTLING;
        phaseStarted = now;
        return 0.0;
      }
      case SETTLING -> {
        if (now - phaseStarted < SETTLE_SECONDS) return 0.0;
        phase = Phase.COLLECTING;
        phaseStarted = now;
        stallStarted = Double.NaN;
        return base;
      }
      case COLLECTING -> {
        boolean stalled = usable && now - phaseStarted >= STARTUP_GRACE_SECONDS
            && Math.abs(velocityRps) <= 5.0 && statorAmps >= 45.0;
        if (!stalled) {
          stallStarted = Double.NaN;
          return base;
        }
        if (!Double.isFinite(stallStarted)) stallStarted = now;
        if (now - stallStarted < STALL_CONFIRM_SECONDS) return base;
        stallStarted = Double.NaN;
        phaseStarted = now;
        if (attempts >= MAX_ATTEMPTS) phase = Phase.LOCKED;
        else {
          attempts++;
          phase = Phase.STOPPING;
        }
        return 0.0;
      }
      default -> { return 0.0; }
    }
  }

  Phase phase() { return phase; }
  int attempts() { return attempts; }

  private void interruptToSettle(double now) {
    phase = Phase.SETTLING;
    phaseStarted = now;
    stallStarted = Double.NaN;
  }

  /** Independent periodic guard: a paused requester cannot leave a reverse pulse retained. */
  boolean reverseExpired(double now) {
    return phase == Phase.REVERSING && (!Double.isFinite(now)
        || !Double.isFinite(phaseStarted) || now < phaseStarted || now < lastRequest
        || now - phaseStarted >= REVERSE_SECONDS);
  }

  void reset() {
    phase = Phase.COLLECTING;
    attempts = 0;
    lastRequest = phaseStarted = stallStarted = Double.NaN;
  }
}
