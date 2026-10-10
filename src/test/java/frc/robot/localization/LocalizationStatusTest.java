package frc.robot.localization;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.localization.LocalizationStatus.Level;
import org.junit.jupiter.api.Test;

class LocalizationStatusTest {

  private static LocalizationStatus status() {
    return new LocalizationStatus(new LocalizationStatus.Config());
  }

  @Test
  void aFreshAgreeingFixIsTrustedAndDecaysWithoutFixes() {
    LocalizationStatus s = status();
    assertEquals(Level.LOST, s.update(0.0, true, true, true, false), "never seen a tag");

    s.recordFix(10.0, 0.05);
    assertEquals(Level.TRUSTED, s.update(10.2, true, true, true, false));
    assertTrue(s.trustworthy());
    assertTrue(s.healthy());

    // No fix for 1 s: still HEALTHY (recent fix), no longer TRUSTED.
    assertEquals(Level.HEALTHY, s.update(11.0, true, true, true, false));
    assertTrue(s.trustworthy(), "short no-slip vision gap can score from odometry");
    assertFalse(s.update(11.6, true, true, true, false) == Level.TRUSTED);
    assertFalse(s.trustworthy(), "scoring carry expires from the actual fix, not each loop");
    // 2.9 s: past the fix window, but TRUSTED 2.7 s ago and nothing slipping carries it.
    assertEquals(Level.HEALTHY, s.update(12.9, true, true, true, false));
    // The same moment with a wheel slipping: the wheels are not to be believed.
    assertEquals(Level.DEGRADED, s.update(12.9, true, true, true, true));
    assertEquals(Level.DEGRADED, s.update(17.0, true, true, true, false));
    assertEquals(Level.LOST, s.update(18.5, true, true, true, false));
    assertFalse(s.healthy(), "LOST picks the FALLBACK pipelines");

    // One fresh fix brings it straight back.
    s.recordFix(19.0, 0.02);
    assertEquals(Level.TRUSTED, s.update(19.1, true, true, true, false));
  }

  @Test
  void slipOrContradictoryFixRevokesScoringCarryUntilANewAgreeingFix() {
    LocalizationStatus s = status();
    s.update(0.0, true, false, true, false);
    s.recordFix(10.0, 0.01);
    s.update(10.1, true, true, true, false);
    s.update(10.8, true, true, true, false);
    assertTrue(s.trustworthy());
    s.update(10.9, true, true, true, true);
    assertFalse(s.trustworthy());
    s.update(11.0, true, true, true, false);
    assertFalse(s.trustworthy(), "settling alone cannot repair a slipped anchor");
    s.recordFix(11.1, 0.02);
    s.update(11.2, true, true, true, false);
    s.update(11.8, true, true, true, false);
    assertTrue(s.trustworthy());
    s.recordFix(11.9, 0.8);
    s.update(12.0, true, true, true, false);
    assertFalse(s.trustworthy(), "a disagreement cannot borrow the prior anchor's confidence");
  }

  @Test
  void anImpactRevokesEvenAFreshFixUntilANewerFixArrives() {
    LocalizationStatus s = status();
    s.recordFix(10, .01);
    assertEquals(Level.TRUSTED, s.update(10.1, true, true, true, false));
    s.update(10.2, true, true, true, true);
    assertFalse(s.trustworthy());
    s.update(10.3, true, true, true, false);
    assertFalse(s.trustworthy(), "pre-impact fix is not restored merely by settling");
    s.recordFix(10.4, .01);
    assertEquals(Level.TRUSTED, s.update(10.41, true, true, true, false));
  }

  @Test
  void aDelayedPreImpactSolveCannotRestoreTrustAfterTheCollision() {
    LocalizationStatus s = status();
    s.recordFix(10.0, .01);
    assertEquals(Level.TRUSTED, s.update(10.1, true, true, true, false));
    s.update(10.3, true, true, true, true);
    s.recordFix(10.2, .01); // Captured before impact, received after it.
    s.update(10.35, true, true, true, false);
    assertFalse(s.trustworthy(), "newer than the old fix is not necessarily post-impact");
    s.recordFix(10.31, .01);
    assertEquals(Level.TRUSTED, s.update(10.36, true, true, true, false));
  }

  @Test
  void aFixThatDisagreesIsNotTrusted() {
    LocalizationStatus s = status();
    s.recordFix(5.0, 0.30);
    assertEquals(Level.HEALTHY, s.update(5.1, true, true, true, false), "0.30 m off: aim yes, score no");
    s.recordFix(6.0, 0.80);
    assertEquals(Level.DEGRADED, s.update(6.1, true, true, true, false), "0.80 m off: the pose was wrong");
  }

  @Test
  void visionOffUnseededOrOffTheFieldIsLost() {
    LocalizationStatus s = status();
    s.recordFix(1.0, 0.0);
    assertEquals(Level.LOST, s.update(1.1, false, true, true, false));
    assertEquals("vision switched off", s.why());
    assertEquals(Level.LOST, s.update(1.1, true, false, true, false));
    assertEquals(Level.LOST, s.update(1.1, true, true, false, false));
    s.recordFix(1.15, 0.0);
    assertEquals(Level.TRUSTED, s.update(1.2, true, true, true, false));
    assertEquals("", s.why());
  }

  @Test
  void anOlderFixArrivingLateDoesNotRewindTheClock() {
    LocalizationStatus s = status();
    s.recordFix(10.0, 0.0);
    s.recordFix(9.0, 0.9);
    assertEquals(Level.TRUSTED, s.update(10.1, true, true, true, false));
  }

  @Test
  void captureAgeRatherThanArrivalTimeBoundsScoringCarry() {
    LocalizationStatus s = status();
    // A 400 ms delayed solve arrives at 10.4, but still describes the robot at 10.0.
    s.recordFix(10.0, 0.01);
    assertEquals(Level.TRUSTED, s.update(10.4, true, true, true, false));
    s.update(11.49, true, true, true, false);
    assertTrue(s.trustworthy());
    s.update(11.51, true, true, true, false);
    assertFalse(s.trustworthy(), "arrival latency must not extend the scoring carry window");
  }

  @Test
  void theFieldCentreIsTheUnplaceableFix() {
    assertTrue(LocalizationStatus.isUnplaceable(8.2705, 4.0345));
    assertTrue(LocalizationStatus.isUnplaceable(8.29, 4.04));
    assertFalse(LocalizationStatus.isUnplaceable(8.40, 4.03));
    assertFalse(LocalizationStatus.isUnplaceable(3.0, 4.0));
  }
}
