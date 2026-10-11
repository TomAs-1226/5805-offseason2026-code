package frc.robot.drive;

import frc.lib.catalyst.autonomy.VelocityLimiter;

/** Forget an unattained retained velocity once when the driver reverses ordinary teleop motion. */
public final class ReversalAnchor {
  static final double MIN_REQUEST_MPS = .25;
  static final double MIN_MEASURED_MPS = .05;
  static final double MIN_UNATTAINED_MPS = .25;
  static final double MAX_MEASUREMENT_AGE_S = .1;
  private double lastX;
  private double lastY;

  public void reset() {
    lastX = lastY = 0;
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
    if (!normalTeleop || !(Double.isFinite(wantX) && Double.isFinite(wantY))) {
      reset();
      return false;
    }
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
    double measuredSpeed = Math.hypot(measuredX, measuredY);
    if (measuredSpeed < MIN_MEASURED_MPS || measuredSpeed > maxSpeed
        || retainedSpeed - measuredSpeed < MIN_UNATTAINED_MPS) return false;
    // Both velocities must still point along the old motion and oppose the new request. Reject
    // wheel noise or a sliding robot moving sideways rather than changing the command's direction.
    if (retained[0] * measuredX + retained[1] * measuredY < .95 * retainedSpeed * measuredSpeed
        || measuredX * wantX + measuredY * wantY > -.5 * measuredSpeed * requested) return false;
    limiter.reset(measuredX, measuredY);
    return true;
  }
}
