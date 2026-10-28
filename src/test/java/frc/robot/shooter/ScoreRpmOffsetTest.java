package frc.robot.shooter;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;
import org.wpilib.networktables.NetworkTableInstance;

class ScoreRpmOffsetTest {
  @Test void sevenPointFiveRpmCorrectionIsAdditiveAtEveryDistanceAndDoesNotAlterManualOrShuttle() {
    var nt = NetworkTableInstance.getDefault();
    var offset = nt.getEntry(ShooterConfig.SCORE_RPM_OFFSET_KEY);
    var manual = nt.getEntry(ShooterConfig.MANUAL_SCORE_RPM_KEY);
    try {
      assertEquals(-7.5, ShooterConfig.DEFAULT_SCORE_RPM_OFFSET);
      offset.setDouble(-7.5);
      double shuttle = ShooterConfig.feedingRpm(8.71);
      for (double distance : new double[] {1.42, 1.9558, 2.79, 3.46, 4.92}) {
        assertEquals(ShooterConfig.baseScoringRpm(distance) * ShooterConfig.scoringCorrectionMultiplier(distance) - 7.5,
            ShooterConfig.scoringRpm(distance), 1e-9);
      }
      manual.setDouble(1450);
      assertEquals(1450, ShooterConfig.manualScoringRpm(ShooterConfig.scoringRpm(2.79), false));
      offset.setDouble(1000); assertEquals(100, ShooterConfig.scoreRpmOffset());
      offset.setDouble(-1000); assertEquals(-100, ShooterConfig.scoreRpmOffset());
      offset.setDouble(Double.NaN); assertEquals(-7.5, ShooterConfig.scoreRpmOffset());
      assertEquals(shuttle, ShooterConfig.feedingRpm(8.71), 1e-9);
    } finally {
      offset.setDouble(ShooterConfig.DEFAULT_SCORE_RPM_OFFSET); manual.setDouble(0);
    }
  }
}
