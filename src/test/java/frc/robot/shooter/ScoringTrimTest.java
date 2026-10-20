package frc.robot.shooter;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;
import org.wpilib.networktables.NetworkTableInstance;

class ScoringTrimTest {
  @Test void smallScoringReductionLeavesShuttleAndExactManualTargetsUnchanged() {
    var nt = NetworkTableInstance.getDefault();
    var score = nt.getEntry(ShooterConfig.SCORE_RPM_TRIM_KEY);
    nt.getEntry(ShooterConfig.SCORE_RPM_OFFSET_KEY).setDouble(0);
    var manual = nt.getEntry(ShooterConfig.MANUAL_SCORE_RPM_KEY);
    try {
      score.setDouble(1.0);
      double original = ShooterConfig.scoringRpm(2.79);
      double shuttle = ShooterConfig.feedingRpm(8.71);
      score.setDouble(ShooterConfig.DEFAULT_SCORE_RPM_TRIM);
      assertEquals(original * (1555.0 / 1560.0), ShooterConfig.scoringRpm(2.79), 1e-9);
      assertEquals(shuttle, ShooterConfig.feedingRpm(8.71), 1e-9);
      manual.setDouble(1450.0);
      assertEquals(1450.0, ShooterConfig.manualScoringRpm(ShooterConfig.scoringRpm(2.79), false));
      assertEquals(ShooterConfig.scoringRpm(2.79),
          ShooterConfig.manualScoringRpm(ShooterConfig.scoringRpm(2.79), true));
      score.setDouble(Double.NaN);
      assertEquals(ShooterConfig.DEFAULT_SCORE_RPM_TRIM, ShooterConfig.scoreRpmTrim());
      score.setDouble(99);
      assertEquals(1.4, ShooterConfig.scoreRpmTrim());
    } finally {
      nt.getEntry(ShooterConfig.SCORE_RPM_OFFSET_KEY).setDouble(ShooterConfig.DEFAULT_SCORE_RPM_OFFSET);
      score.setDouble(ShooterConfig.DEFAULT_SCORE_RPM_TRIM);
      manual.setDouble(0.0);
    }
  }
}
