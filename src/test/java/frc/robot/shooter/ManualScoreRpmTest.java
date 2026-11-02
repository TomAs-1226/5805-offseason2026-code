package frc.robot.shooter;

import static org.junit.jupiter.api.Assertions.assertEquals;
import org.junit.jupiter.api.Test;
import org.wpilib.networktables.NetworkTableInstance;

class ManualScoreRpmTest {
  @Test void invalidTargetsRestoreBaselineAndPositiveTargetsAreBounded() {
    assertEquals(0.0, ShooterConfig.safeManualScoreRpm(Double.NaN));
    assertEquals(0.0, ShooterConfig.safeManualScoreRpm(Double.POSITIVE_INFINITY));
    assertEquals(0.0, ShooterConfig.safeManualScoreRpm(-1.0));
    assertEquals(0.0, ShooterConfig.safeManualScoreRpm(0.0));
    assertEquals(800.0, ShooterConfig.safeManualScoreRpm(1.0));
    assertEquals(3000.0, ShooterConfig.safeManualScoreRpm(9000.0));
    assertEquals(1450.0, ShooterConfig.safeManualScoreRpm(1450.0));
  }

  @Test void overrideIsExactWithoutChangingTableOrShuttleAndAutoAlwaysUsesBaseline() {
    var entry = NetworkTableInstance.getDefault().getEntry(ShooterConfig.MANUAL_SCORE_RPM_KEY);
    double baseline = ShooterConfig.scoringRpm(2.79);
    double feed = ShooterConfig.feedingRpm(8.71);
    try {
      entry.setDouble(1450.0);
      assertEquals(1450.0, ShooterConfig.manualScoringRpm(baseline, false));
      assertEquals(baseline, ShooterConfig.manualScoringRpm(baseline, true));
      assertEquals(baseline, ShooterConfig.scoringRpm(2.79));
      assertEquals(feed, ShooterConfig.feedingRpm(8.71));
      ShooterConfig.clearManualScoringRpm();
      assertEquals(0.0, entry.getDouble(-1));
      assertEquals(baseline, ShooterConfig.manualScoringRpm(baseline, false));
    } finally {
      entry.setDouble(0.0);
    }
  }
}
