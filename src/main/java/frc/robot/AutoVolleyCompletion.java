package frc.robot;

/** Confirmed empty ends a volley; a loaded minimum counts active feeding, never readiness pauses. */
final class AutoVolleyCompletion {
  static final double EMPTY_CONFIRM_SECONDS = .35;
  private boolean feedingSeen;
  private boolean fuelSeen;
  private boolean lastFeeding;
  private double feedingSeconds;
  private double emptySince = Double.NaN;
  private double lastNow = Double.NaN;

  boolean finished(double now, double start, double minimum, double maximum,
      boolean feeding, boolean rangeValid, boolean fuelPresent) {
    double elapsed = now - start;
    if (!Double.isFinite(now) || !Double.isFinite(start) || elapsed < 0) {
      emptySince = lastNow = Double.NaN;
      lastFeeding = false;
      return false;
    }
    // Absolute bounds remain authoritative even when no shot or valid sensor ever arrives.
    if (elapsed >= maximum) return true;
    boolean clockContinuous = !Double.isFinite(lastNow) || now >= lastNow && now - lastNow <= .10;
    if (clockContinuous && Double.isFinite(lastNow) && lastFeeding && feeding) {
      feedingSeconds += Math.max(0, now - lastNow);
    }
    lastNow = now;
    lastFeeding = feeding;
    feedingSeen |= feeding;
    fuelSeen |= rangeValid && fuelPresent;
    // A hopper that has been reliably empty since entry has no volley to wait for. Once any
    // Fuel has been observed, only actual feeding can establish that the volley cleared it.
    boolean emptyAtEntry = !fuelSeen;
    if (!clockContinuous || !rangeValid || fuelPresent || !emptyAtEntry && (!feedingSeen || !feeding)) {
      emptySince = Double.NaN;
      return false;
    }
    if (!Double.isFinite(emptySince)) emptySince = now;
    return (emptyAtEntry || feedingSeconds + 1e-9 >= minimum)
        && now - emptySince >= EMPTY_CONFIRM_SECONDS;
  }

  void reset() {
    feedingSeen = false;
    fuelSeen = false;
    lastFeeding = false;
    feedingSeconds = 0;
    emptySince = lastNow = Double.NaN;
  }

  double feedingSeconds() { return feedingSeconds; }
}
