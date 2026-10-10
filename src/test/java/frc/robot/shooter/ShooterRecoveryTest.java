package frc.robot.shooter;

import static org.junit.jupiter.api.Assertions.assertEquals;
import org.junit.jupiter.api.Test;

class ShooterRecoveryTest {
  @Test void assistsOnlyUnderspeedWithinTheExistingCurrentSafeguards() {
    assertEquals(0.0, ShooterConfig.recoveryAssistAmps(1500, 1500));
    assertEquals(0.0, ShooterConfig.recoveryAssistAmps(1600, 1500));
    assertEquals(5.0, ShooterConfig.recoveryAssistAmps(1400, 1500));
    assertEquals(10.0, ShooterConfig.recoveryAssistAmps(0, 1500));
    assertEquals(0.0, ShooterConfig.recoveryAssistAmps(Double.NaN, 1500));
    assertEquals(0.0, ShooterConfig.recoveryAssistAmps(0, Double.POSITIVE_INFINITY));
    assertEquals(0.0, ShooterConfig.recoveryAssistAmps(0, 0));
    assertEquals(80.0, ShooterConfig.PEAK_FORWARD_TORQUE_CURRENT);
    assertEquals(3.0, ShooterConfig.KP);
  }
}
