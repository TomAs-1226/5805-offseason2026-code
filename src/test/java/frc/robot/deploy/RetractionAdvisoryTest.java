package frc.robot.deploy;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

class RetractionAdvisoryTest {
  private static RetractionAdvisory.Side side(double t, double inches, double amps) {
    return new RetractionAdvisory.Side(inches, amps, t, true);
  }

  @Test
  void q66PartialTuckAcceptsBothFreshCalibratedSidesOnlyForBumpClearance() {
    assertTrue(RetractionAdvisory.bumpReady(1, true, true, side(1, 7.30, 27), side(1, 10.22, 49)));
    assertFalse(RetractionAdvisory.bumpReady(1, true, true, side(1, 7.30, 27), side(1, 12.55, 49)));
    assertFalse(RetractionAdvisory.bumpReady(1, false, true, side(1, 7, 0), side(1, 7, 0)));
    assertFalse(RetractionAdvisory.bumpReady(1, true, false, side(1, 7, 0), side(1, 7, 0)));
    assertFalse(RetractionAdvisory.bumpReady(1, true, true, side(.8, 7, 0), side(1, 7, 0)));
    assertFalse(RetractionAdvisory.bumpReady(1, true, true, side(1, Double.NaN, 0), side(1, 7, 0)));
    assertFalse(RetractionAdvisory.bumpReady(1, true, true, side(1, 4, 0), side(1, 7, 0)));
    assertFalse(RetractionAdvisory.bumpReady(1, true, true, side(1.02, 7, 0), side(1, 7, 0)));
    assertFalse(RetractionAdvisory.bumpReady(1, true, true, side(.94, 7, 0), side(1, 7, 0)));
  }

  @Test
  void q66BoundFollowerIsIdentifiedEvenWhileLeaderRetracts() {
    var advisory = new RetractionAdvisory();
    RetractionAdvisory.Result result = null;
    // Q66: follower remained around 10.5 in at ~50 A while the leader returned toward 7 in.
    for (int i = 0; i <= 30; i++) {
      double t = i * .02;
      result = advisory.update(t, true, 7,
          side(t, 10.50 - 4 * t, 32), side(t, 10.50 - .10 * t, 49));
    }
    assertNotNull(result);
    assertFalse(result.leaderStalled(), "one moving side must not mask or inherit the other's stall");
    assertTrue(result.followerStalled());
    assertTrue(result.sideMismatch());
    assertEquals("FOLLOWER STALLED RETRACTING", result.blocker());
  }

  @Test
  void normalLoadedPairedMotionAndLowCurrentHoldingAreNotStalls() {
    var advisory = new RetractionAdvisory();
    for (int i = 0; i <= 40; i++) {
      double t = i * .02;
      var result = advisory.update(t, true, 7,
          side(t, 12 - 4 * t, 49), side(t, 12.1 - 4 * t, 50));
      assertFalse(result.stalled());
      assertFalse(result.sideMismatch());
    }
    for (int i = 41; i <= 80; i++) {
      double t = i * .02;
      assertFalse(advisory.update(t, true, 7, side(t, 8, 20), side(t, 8.1, 20)).stalled());
    }
  }

  @Test
  void validSideCanConfirmWithStalePartnerButUnknownSideCannotInventStallOrMismatch() {
    var advisory = new RetractionAdvisory();
    for (int i = 0; i <= 30; i++) {
      double t = i * .02;
      var result = advisory.update(t, true, 7,
          new RetractionAdvisory.Side(Double.NaN, 50, t, false), side(t, 10.2, 50));
      assertFalse(result.leaderStalled());
      assertFalse(result.sideMismatch());
      if (i == 30) assertTrue(result.followerStalled());
    }
    var stale = advisory.update(.62, true, 7, side(.3, 10, 50), side(.3, 10, 50));
    assertFalse(stale.stalled());
    assertFalse(stale.samplesFresh());
    assertEquals("DEPLOY DATA STALE OR INCOHERENT", stale.blocker());
    for (int i = 32; i < 40; i++) {
      double t = i * .02;
      assertFalse(advisory.update(t, true, 7, side(t, 10, 50), side(t, 10, 50)).stalled(),
          "fresh resumption must confirm again rather than borrowing stale time");
    }
  }

  @Test
  void repeatedOrIncoherentFramesAndClockGapsCannotAccumulateEvidence() {
    var advisory = new RetractionAdvisory();
    for (int i = 0; i <= 5; i++) {
      double t = i * .02;
      assertFalse(advisory.update(t, true, 7, side(0, 10, 50), side(0, 12, 50)).stalled());
    }
    for (int i = 6; i <= 30; i++) {
      double t = i * .02;
      var result = advisory.update(t, true, 7, side(t, 10 - t, 20), side(t - .06, 12 - t, 20));
      assertFalse(result.sideMismatch());
      assertFalse(result.samplesFresh());
    }
    for (int i = 31; i <= 40; i++) {
      double t = i * .02;
      advisory.update(t, true, 7, side(t, 10, 50), side(t, 10, 50));
    }
    assertFalse(advisory.update(1.5, true, 7, side(1.5, 10, 50), side(1.5, 10, 50)).stalled());
    assertFalse(advisory.update(1.48, true, 7, side(1.48, 10, 50), side(1.48, 10, 50)).stalled());
    assertFalse(advisory.update(Double.NaN, true, 7, side(1.5, 10, 50), side(1.5, 10, 50)).stalled());
  }

  @Test
  void releaseArrivalAndExtensionClearAdvisoryWithoutChangingAnyMotionRequest() {
    var advisory = new RetractionAdvisory();
    for (int i = 0; i <= 30; i++) {
      double t = i * .02;
      advisory.update(t, true, 7, side(t, 10, 50), side(t, 12, 50));
    }
    assertTrue(advisory.result().stalled());
    assertTrue(advisory.result().sideMismatch());
    var released = advisory.update(.62, false, 7, side(.62, 10, 50), side(.62, 12, 50));
    assertFalse(released.stalled());
    assertFalse(released.sideMismatch());
    assertEquals("NONE", released.blocker());
    assertFalse(advisory.update(.64, true, 7, side(.64, 7.2, 50), side(.64, 7.2, 50)).stalled());
    assertFalse(advisory.update(.66, true, 12.55, side(.66, 10, 50), side(.66, 10, 50)).stalled());
  }
}
