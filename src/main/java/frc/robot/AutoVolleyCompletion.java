package frc.robot;

/** An auto volley ends on confirmed empty feedback, never on missing range or a readiness pause. */
final class AutoVolleyCompletion {
  static final double EMPTY_CONFIRM_SECONDS = .35;
  private boolean feedingSeen;
  private double emptySince = Double.NaN;
  private double lastNow = Double.NaN;

  boolean finished(double now, double start, double minimum, double maximum,
      boolean feeding, boolean rangeValid, boolean fuelPresent) {
    double elapsed = now - start;
    if (!Double.isFinite(now) || !Double.isFinite(start) || elapsed < 0) {
      emptySince = lastNow = Double.NaN;
      return false;
    }
    // Absolute bounds remain authoritative even when no shot or valid sensor ever arrives.
    if (elapsed >= maximum) return true;
    boolean clockContinuous = !Double.isFinite(lastNow) || now >= lastNow && now - lastNow <= .10;
    lastNow = now;
    feedingSeen |= feeding;
    if (!clockContinuous || !feedingSeen || !feeding || !rangeValid || fuelPresent) {
      emptySince = Double.NaN;
      return false;
    }
    if (!Double.isFinite(emptySince)) emptySince = now;
    return elapsed >= minimum && now - emptySince >= EMPTY_CONFIRM_SECONDS;
  }

  void reset() {
    feedingSeen = false;
    emptySince = lastNow = Double.NaN;
  }
}
