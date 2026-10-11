package frc.robot.drive;

import frc.lib.catalyst.autonomy.VelocityLimiter;

/** Forget an unattained retained velocity once when the driver reverses ordinary teleop motion. */
public final class ReversalAnchor {
  static final double MIN_REQUEST_MPS = .25;
  static final double MIN_MEASURED_MPS = .05;
  static final double MIN_UNATTAINED_MPS = .25;
  static final double MAX_MEASUREMENT_AGE_S = .1;
  static final double STATIONARY_CONFIRM_S = .04;
  private double lastX;
  private double lastY;
  private double quietSince = Double.NaN;
  private double lastCapture = Double.NaN;

  public void reset() {
    lastX = lastY = 0;
    quietSince = lastCapture = Double.NaN;
  }

  /**
   * A fresh agreeing wheel velocity may replace a higher retained command, never a higher actual
   * speed. The caller then applies its unchanged vector launch/braking limits from this anchor.
   * Each request direction is consumed even when its measurement is unusable: stale data must not
   * buy repeated re-anchors later during the same reversal. Small center-stick noise is ignored.
   */
  public boolean update(VelocityLimiter limiter, boolean normalTeleop, double wantX, double wantY,
      double measuredX, double measuredY, double measurementAge, boolean trustworthyMotion,
      double maxSpeed) {
    return update(limiter, normalTeleop, wantX, wantY, measuredX, measuredY, measurementAge,
        trustworthyMotion, maxSpeed, Double.NaN);
  }

  /** Capture time is Phoenix's monotonic timestamp; repeated cached frames cannot confirm rest. */
  public boolean update(VelocityLimiter limiter, boolean normalTeleop, double wantX, double wantY,
      double measuredX, double measuredY, double measurementAge, boolean trustworthyMotion,
      double maxSpeed, double measurementCapturedAt) {
    if (!normalTeleop || !(Double.isFinite(wantX) && Double.isFinite(wantY))) {
      reset();
      return false;
    }
    boolean usable = trustworthyMotion && Double.isFinite(measurementAge) && measurementAge >= 0
        && measurementAge <= MAX_MEASUREMENT_AGE_S && Double.isFinite(measuredX)
        && Double.isFinite(measuredY) && Double.isFinite(maxSpeed) && maxSpeed > 0;
    double measuredSpeed = Math.hypot(measuredX, measuredY);
    boolean quiet = confirmStationary(usable && measuredSpeed <= MIN_MEASURED_MPS,
        measurementCapturedAt);
    double requested = Math.hypot(wantX, wantY);
    if (requested < MIN_REQUEST_MPS) return false;
    double previousRequest = Math.hypot(lastX, lastY);
    boolean reversed = previousRequest >= MIN_REQUEST_MPS
        && wantX * lastX + wantY * lastY <= -.5 * requested * previousRequest;
    lastX = wantX;
    lastY = wantY;
    if (!reversed || !trustworthyMotion
        || !(Double.isFinite(measurementAge) && measurementAge >= 0
            && measurementAge <= MAX_MEASUREMENT_AGE_S)
        || !(Double.isFinite(measuredX) && Double.isFinite(measuredY)
            && Double.isFinite(maxSpeed) && maxSpeed > 0)) return false;

    double[] retained = limiter.velocity();
    double retainedSpeed = Math.hypot(retained[0], retained[1]);
    if (quiet && retainedSpeed - measuredSpeed >= MIN_UNATTAINED_MPS
        && retained[0] * wantX + retained[1] * wantY <= -.5 * retainedSpeed * requested) {
      limiter.reset(measuredX, measuredY);
      return true;
    }
    if (measuredSpeed < MIN_MEASURED_MPS || measuredSpeed > maxSpeed
        || retainedSpeed - measuredSpeed < MIN_UNATTAINED_MPS) return false;
    // Both velocities must still point along the old motion and oppose the new request. Reject
    // wheel noise or a sliding robot moving sideways rather than changing the command's direction.
    if (retained[0] * measuredX + retained[1] * measuredY < .95 * retainedSpeed * measuredSpeed
        || measuredX * wantX + measuredY * wantY > -.5 * measuredSpeed * requested) return false;
    limiter.reset(measuredX, measuredY);
    return true;
  }

  private boolean confirmStationary(boolean quiet, double capture) {
    if (!quiet || !Double.isFinite(capture)) {
      quietSince = lastCapture = Double.NaN;
      return false;
    }
    if (!Double.isFinite(lastCapture) || capture < lastCapture
        || capture - lastCapture > MAX_MEASUREMENT_AGE_S) quietSince = capture;
    lastCapture = capture;
    return capture - quietSince >= STATIONARY_CONFIRM_S;
  }
}
