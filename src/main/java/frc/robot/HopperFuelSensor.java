package frc.robot;

/** Bulk hopper occupancy from Numbers' CANrange; not a per-ball shooter beam break. */
final class HopperFuelSensor {
  private HopperFuelSensor() {}

  static boolean belowThreshold(boolean enabled, boolean connected, boolean freshAndValid,
      double meters, double thresholdMeters) {
    return enabled && connected && freshAndValid
        && Double.isFinite(meters) && meters > 0.0
        && Double.isFinite(thresholdMeters) && thresholdMeters > 0.0
        && meters < thresholdMeters;
  }
}
