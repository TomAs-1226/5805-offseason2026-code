package frc.robot;

/** Bulk hopper occupancy from Numbers' CANrange; not a per-ball shooter beam break. */
final class HopperFuelSensor {
  private HopperFuelSensor() {}

  record Occupancy(boolean valid, boolean present) {}

  /** Empty is knowable only with a usable measurement and usable occupancy threshold. */
  static Occupancy occupancy(boolean enabled, boolean connected, boolean freshAndValid,
      double meters, double thresholdMeters) {
    boolean valid = enabled && connected && freshAndValid
        && Double.isFinite(meters) && meters > 0.0
        && Double.isFinite(thresholdMeters) && thresholdMeters > 0.0;
    return new Occupancy(valid, valid && meters < thresholdMeters);
  }

  static boolean belowThreshold(boolean enabled, boolean connected, boolean freshAndValid,
      double meters, double thresholdMeters) {
    return enabled && connected && freshAndValid
        && Double.isFinite(meters) && meters > 0.0
        && Double.isFinite(thresholdMeters) && thresholdMeters > 0.0
        && meters < thresholdMeters;
  }
}
