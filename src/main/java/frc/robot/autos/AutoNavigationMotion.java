package frc.robot.autos;

import frc.lib.catalyst.physics.estimation.WheelMotionObserver;

/** Navigation may consume the observer's brief unconfirmed inertial bridge, never unchecked wheels. */
public final class AutoNavigationMotion {
  private AutoNavigationMotion() {}

  public static boolean usable(WheelMotionObserver.State motion, double now,
      double differentialSlip, boolean recentCollision) {
    double age = now - motion.timestampSeconds();
    if (!Double.isFinite(age) || age < 0 || age > .10) return false;
    if (motion.usable()) return true;
    // The observer itself limits the bridge to0.60s and latches confirmed contradictions. Do not
    // make its first small candidate a zero-drive command that creates another braking transient.
    // Large instantaneous disagreement, differential slip and impact remain immediate stops.
    return motion.mode() == WheelMotionObserver.Mode.INERTIAL
        && !motion.requiresAbsoluteFix() && motion.accelerationAvailable()
        && Double.isFinite(motion.disagreementMps()) && motion.disagreementMps() >= 0
        && motion.disagreementMps() < .35
        && Double.isFinite(differentialSlip) && differentialSlip >= 0 && differentialSlip < .5
        && !recentCollision;
  }
}
