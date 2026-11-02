package frc.robot.intake;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import org.junit.jupiter.api.Test;

/** Paired stall evidence keeps speed/current from the same motor and excludes stale observations. */
class IntakeMotorLoadsTest {
  private static Intake.MotorLoad load(double speed, double current, boolean fresh) {
    return new Intake.MotorLoad(speed, current, fresh);
  }

  @Test
  void eitherFreshMeasuredStallWinsEvenWhenItsPartnerIsStaleOrHealthy() {
    var stall = load(-4, 50, true);
    for (var partner : new Intake.MotorLoad[] {load(80, 60, true), load(0, 80, false), null}) {
      assertEquals(stall, Intake.combinedMotorLoad(stall, partner));
      assertEquals(stall, Intake.combinedMotorLoad(partner, stall));
    }
  }

  @Test
  void unrelatedLowSpeedAndHighCurrentCannotInventAStall() {
    var slowlyUnloaded = load(0, 12, true);
    var fastLoaded = load(65, 60, true);
    var combined = Intake.combinedMotorLoad(slowlyUnloaded, fastLoaded);
    assertEquals(fastLoaded, combined);
    assertTrue(Math.abs(combined.velocityRps()) > 5);
    for (var invalid : new Intake.MotorLoad[] {load(0, 80, false), load(Double.NaN, 80, true),
        load(0, Double.POSITIVE_INFINITY, true), null}) {
      assertTrue(!Intake.combinedMotorLoad(fastLoaded, invalid).fresh());
      assertTrue(!Intake.combinedMotorLoad(invalid, slowlyUnloaded).fresh());
    }
  }

  @Test
  void aValidFollowerStallConfirmsAndRetainsTheSameBoundedRecoveryWithStaleLeader() {
    var recovery = new IntakeJamRecovery();
    var staleLeader = load(80, 12, false);
    var follower = load(0, 60, true);
    double output = 0;
    for (int i = 0; i <= 24; i++) {
      var sample = Intake.combinedMotorLoad(staleLeader, follower);
      output = recovery.voltage(i * .02, true, 7.2, sample.velocityRps(), sample.statorAmps(), sample.fresh());
    }
    assertEquals(0, output);
    assertEquals(IntakeJamRecovery.Phase.STOPPING, recovery.phase());
    assertEquals(1, recovery.attempts());
    var sample = Intake.combinedMotorLoad(staleLeader, follower);
    assertEquals(-4, recovery.voltage(.60, true, 7.2,
        sample.velocityRps(), sample.statorAmps(), sample.fresh()));
    assertEquals(1, recovery.attempts());
  }
}
