package frc.robot.shooter;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;
import org.wpilib.networktables.NetworkTableInstance;

class MeasuredShotTableTest {
  @Test void noMeasurementsPreserveBaselineAndPartialInvalidPairsAreIgnored() {
    for (double distance : new double[] {1.0, 1.42, 1.9558, 2.79, 3.46, 4.92, 6.0}) {
      assertEquals(ShooterConfig.DISTANCE_TO_SCORE_RPM.get(distance),
          ShooterConfig.interpolateScoringRpm(distance, new double[] {0, 1.95, Double.NaN, 9},
              new double[] {1450, 0, 1500, 1500}), 1e-9);
    }
    assertFalse(ShooterConfig.validTunedPoint(1.95, 799));
    assertFalse(ShooterConfig.validTunedPoint(.99, 1400));
    assertFalse(ShooterConfig.validTunedPoint(6.01, 1400));
    assertFalse(ShooterConfig.validTunedPoint(2, Double.POSITIVE_INFINITY));
  }

  @Test void actual77InchMeasurementAndTwoPointInterpolationReplaceCoveredBaselineKnots() {
    double[] distance = {1.9558, 3.5, 0, 0};
    double[] rpm = {1400, 1650, 0, 0};
    assertEquals(1400, ShooterConfig.interpolateScoringRpm(1.9558, distance, rpm), 1e-9);
    assertEquals(1525, ShooterConfig.interpolateScoringRpm((1.9558 + 3.5) / 2, distance, rpm), 1e-9);
    assertEquals(1900, ShooterConfig.interpolateScoringRpm(4.92, distance, rpm), 1e-9);
    assertEquals(1350, ShooterConfig.interpolateScoringRpm(1.42, distance, rpm), 1e-9);
    assertEquals(1650, ShooterConfig.interpolateScoringRpm(3.5, new double[] {3.5, 3.5, 0, 0},
        new double[] {1500, 1650, 0, 0}), 1e-9, "higher slot replaces a duplicate deterministically");
  }

  @Test void successfulDirectRpmIsNotMultipliedTwiceAndClearingPointsRestoresBaseline() {
    var nt = NetworkTableInstance.getDefault();
    try {
      nt.getEntry(ShooterConfig.RPM_TRIM_KEY).setDouble(1.1);
      nt.getEntry(ShooterConfig.NEAR_RPM_TRIM_KEY).setDouble(.9);
      nt.getEntry(ShooterConfig.FAR_RPM_TRIM_KEY).setDouble(1.2);
      nt.getEntry(ShooterConfig.tunedDistanceKey(0)).setDouble(1.9558);
      nt.getEntry(ShooterConfig.tunedRpmKey(0)).setDouble((1400 - ShooterConfig.scoreRpmOffset()) / ShooterConfig.scoringCorrectionMultiplier(1.9558));
      assertEquals(1400, ShooterConfig.scoringRpm(1.9558), 1e-9);
      nt.getEntry(ShooterConfig.tunedDistanceKey(0)).setDouble(0);
      assertEquals(ShooterConfig.DISTANCE_TO_SCORE_RPM.get(1.9558)
          * ShooterConfig.scoringCorrectionMultiplier(1.9558) + ShooterConfig.scoreRpmOffset(), ShooterConfig.scoringRpm(1.9558), 1e-9);
    } finally {
      for (int i = 0; i < ShooterConfig.TUNED_POINT_COUNT; i++) {
        nt.getEntry(ShooterConfig.tunedDistanceKey(i)).setDouble(0);
        nt.getEntry(ShooterConfig.tunedRpmKey(i)).setDouble(0);
      }
      nt.getEntry(ShooterConfig.RPM_TRIM_KEY).setDouble(1);
      nt.getEntry(ShooterConfig.NEAR_RPM_TRIM_KEY).setDouble(1);
      nt.getEntry(ShooterConfig.FAR_RPM_TRIM_KEY).setDouble(1);
    }
  }
}
