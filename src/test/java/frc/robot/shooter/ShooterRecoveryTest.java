package frc.robot.shooter;

import static org.junit.jupiter.api.Assertions.assertEquals;
import org.junit.jupiter.api.Test;

class ShooterRecoveryTest {
  @Test void assistsOnlyUnderspeedWithinTheExistingCurrentSafeguards() {
    assertEquals(0.0, ShooterConfig.recoveryAssistAmps(1500, 1500));
    assertEquals(0.0, ShooterConfig.recoveryAssistAmps(1600, 1500));
    assertEquals(20.0 / 3.0, ShooterConfig.recoveryAssistAmps(1400, 1500), 1e-9);
    assertEquals(15.0, ShooterConfig.recoveryAssistAmps(0, 1500));
    assertEquals(0.0, ShooterConfig.recoveryAssistAmps(Double.NaN, 1500));
    assertEquals(0.0, ShooterConfig.recoveryAssistAmps(0, Double.POSITIVE_INFINITY));
    assertEquals(0.0, ShooterConfig.recoveryAssistAmps(0, 0));
    assertEquals(0.0, ShooterConfig.recoveryAssistAmps(Double.NEGATIVE_INFINITY, 1500));
    assertEquals(0.0, ShooterConfig.recoveryAssistAmps(0, -100));
    assertEquals(40.0 / 3.0, ShooterConfig.recoveryAssistAmps(1300, 1500), 1e-9);
    assertEquals(15.0, ShooterConfig.recoveryAssistAmps(1200, 1500));
    // The assist tapers down continuously as an impact deficit recovers; it neither raises the
    // setpoint nor adds torque during overspeed, where the existing braking loop must take over.
    assertEquals(2.0 / 3.0, ShooterConfig.recoveryAssistAmps(1490, 1500), 1e-9);
    assertEquals(0.0, ShooterConfig.recoveryAssistAmps(1500.01, 1500));
    assertEquals(150.0, ShooterConfig.STATOR_CURRENT_LIMIT);
    assertEquals(25.0, ShooterConfig.SUPPLY_CURRENT_LIMIT);
    assertEquals(80.0, ShooterConfig.PEAK_FORWARD_TORQUE_CURRENT);
    assertEquals(3.0, ShooterConfig.KP);
  }
}
