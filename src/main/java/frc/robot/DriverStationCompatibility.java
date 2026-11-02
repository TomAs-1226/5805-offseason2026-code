package frc.robot;

/** Explicit startup profile: never guess a DS protocol from a disconnected controller. */
final class DriverStationCompatibility {
  private DriverStationCompatibility() {}

  // Gradle/deploy supplies this property. A desktop invocation without it retains the native path.
  static boolean isNi() {
    return "ni".equals(System.getProperty("numbers.driverStation", "first2027"));
  }

  static String profile() {
    return isNi() ? "ni" : "first2027";
  }
}
