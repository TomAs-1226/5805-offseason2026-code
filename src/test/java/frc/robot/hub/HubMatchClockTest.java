package frc.robot.hub;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

class HubMatchClockTest {
  @Test void aMidMatchRestartUsesValidFmsTimeInsteadOfRestartingTheShifts() {
    var clock = new HubMatchClock();
    assertEquals(113, clock.update(23, true, true, false, true, 50), 1e-9);
    assertFalse(clock.synchronizedToFms(), "one retained sample cannot authorize a veto");
    assertEquals(113.2, clock.update(23.2, true, true, false, true, 50), 1e-9);
    assertEquals(114, clock.update(24, true, true, false, true, 49), 1e-9);
    assertTrue(clock.synchronizedToFms());
  }

  @Test void normalFractionalTimingDoesNotFollowWholeSecondFmsSteps() {
    var clock = new HubMatchClock();
    assertEquals(56.71, clock.update(56.71, true, true, false, true, 107), 1e-9);
    assertEquals(56.73, clock.update(56.73, true, true, false, true, 106), 1e-9);
    assertEquals(56.75, clock.update(56.75, true, true, false, true, 106), 1e-9);
  }

  @Test void invalidOrUnavailableTimeCannotSupplyAMadeUpShift() {
    var clock = new HubMatchClock();
    for (double invalid : new double[] {-1, Double.NaN, Double.POSITIVE_INFINITY, 141}) {
      assertEquals(56.7, clock.update(56.7, true, true, false, true, invalid), 1e-9);
    }
    assertFalse(clock.synchronizedToFms());
    assertEquals(56.7, clock.update(56.7, false, true, false, true, 50), 1e-9);
    assertEquals(56.7, clock.update(56.7, true, false, false, true, 50), 1e-9);
  }

  @Test void aTemporaryMissingPacketKeepsTheLastValidClockOffset() {
    var clock = new HubMatchClock();
    clock.update(23, true, true, false, true, 50);
    assertEquals(113.2, clock.update(23.2, true, true, false, true, -1), 1e-9);
  }

  @Test void retainedWholeSecondValueCannotRepeatedlyRewindTheInterpolatedClock() {
    var clock = new HubMatchClock();
    assertEquals(113, clock.update(23, true, true, false, true, 50), 1e-9);
    assertEquals(114.2, clock.update(24.2, true, true, false, true, 50), 1e-9);
    assertEquals(115.5, clock.update(25.5, true, true, false, true, 50), 1e-9);
    assertEquals(115.7, clock.update(25.7, true, true, false, true, -1), 1e-9);
    assertEquals(115.8, clock.update(25.8, true, true, false, true, 50), 1e-9);
    assertEquals(116.0, clock.update(26, true, true, false, true, 47), 1e-9,
        "a genuinely changed valid time can synchronize without disturbing a matching local clock");
  }

  @Test void newPeriodResetCannotCarryAnOldTeleopOffsetIntoANewMatch() {
    var clock = new HubMatchClock();
    clock.update(23, true, true, false, true, 50);
    clock.reset();
    assertFalse(clock.synchronizedToFms());
    assertEquals(0, clock.update(0, true, true, true, false, 20), 1e-9);
    assertEquals(23.02, clock.update(23.02, true, true, false, true, 140), 1e-9);
  }

  @Test void conversionUsesTheActualModeAndRejectsOutOfPeriodReadings() {
    assertEquals(8, HubMatchClock.reportedMatchSeconds(true, true, true, false, 12), 1e-9);
    assertEquals(163, HubMatchClock.reportedMatchSeconds(true, true, false, true, 0), 1e-9);
    assertTrue(Double.isNaN(HubMatchClock.reportedMatchSeconds(true, true, true, false, 21)));
    assertTrue(Double.isNaN(HubMatchClock.reportedMatchSeconds(true, true, false, false, 12)));
    assertTrue(Double.isNaN(HubMatchClock.reportedMatchSeconds(true, true, true, true, 12)));
  }
  @Test void staleInvalidOrDisconnectedClockOpensTheGateAndGoodAdvancingDataRecovers() {
    var clock = new HubMatchClock();
    clock.update(40, true, true, false, true, 123);
    clock.update(41, true, true, false, true, 122);
    assertTrue(clock.synchronizedToFms());
    assertFalse(HubActivity.arrivalIsActive(41, 1.2, java.util.Optional.of(true), clock.synchronizedToFms()));
    clock.update(42.6, true, true, false, true, 122);
    assertFalse(clock.synchronizedToFms());
    assertTrue(HubActivity.arrivalIsActive(42.6, 1.2, java.util.Optional.of(true), clock.synchronizedToFms()));
    clock.update(43, true, true, false, true, 120);
    assertFalse(clock.synchronizedToFms());
    clock.update(44, true, true, false, true, 119);
    assertFalse(clock.synchronizedToFms());
    clock.update(45, true, true, false, true, 118);
    assertTrue(clock.synchronizedToFms(), "three advancing observations reconcile the original clock");
    clock.update(45.1, true, true, false, true, -1);
    assertFalse(clock.synchronizedToFms());
    clock.update(45.2, true, true, false, true, 118);
    assertFalse(clock.synchronizedToFms());
    clock.update(46.2, true, true, false, true, 117);
    assertFalse(clock.synchronizedToFms());
    clock.update(47.2, true, true, false, true, 116);
    assertTrue(clock.synchronizedToFms());
    clock.update(47.3, false, true, false, true, 116);
    assertFalse(clock.synchronizedToFms());
  }

  @Test void backwardOrJumpingFmsTimeCannotHoldAndRecoveryMustMatchTheOriginalProgression() {
    var clock = new HubMatchClock();
    clock.update(40, true, true, false, true, 123);
    clock.update(41, true, true, false, true, 122);
    assertTrue(clock.synchronizedToFms());
    clock.update(41.1, true, true, false, true, 125); // Countdown increased.
    assertFalse(clock.synchronizedToFms());
    clock.update(42.1, true, true, false, true, 121); // Returns to original time; step itself jumps.
    assertFalse(clock.synchronizedToFms());
    for (int t = 43; t <= 45; t++) {
      clock.update(t + .1, true, true, false, true, 163 - t);
      assertEquals(t == 45, clock.synchronizedToFms());
    }
    clock.update(45.2, true, true, false, true, 70); // Implausible jump; never adopt its new epoch.
    assertFalse(clock.synchronizedToFms());
    for (int i = 1; i <= 8; i++) {
      double local = 45.2 + i;
      clock.update(local, true, true, false, true, 70 - i);
      assertFalse(clock.synchronizedToFms(), "1Hz alone cannot legitimize a wrong cumulative epoch");
      assertTrue(HubActivity.arrivalIsActive(local, 1.2, java.util.Optional.of(true), false));
    }
    clock.update(54.2, true, true, false, true, 109); // Correct elapsed54, but a backward step.
    assertFalse(clock.synchronizedToFms());
    for (int t = 55; t <= 57; t++) {
      clock.update(t + .2, true, true, false, true, 163 - t);
      assertEquals(t == 57, clock.synchronizedToFms());
    }
  }

  @Test void repeatedOneSecondDropsEveryTwentyMillisecondsCannotRaceTheShiftSchedule() {
    var clock = new HubMatchClock();
    clock.update(40, true, true, false, true, 123);
    for (int i = 1; i <= 30; i++) {
      double local = 40 + .02 * i;
      double smooth = clock.update(local, true, true, false, true, 123 - i);
      assertEquals(local, smooth, 1e-9, "raced values cannot repeatedly rebase telemetry");
      if (i >= 2) assertFalse(clock.synchronizedToFms());
    }
    clock.update(41.6, true, true, false, true, 92);
    clock.update(42.6, true, true, false, true, 91);
    assertFalse(clock.synchronizedToFms(), "a new wrong-offset1Hz sequence cannot erase raced history");
    clock.update(43.6, true, true, false, true, 120); // Returns to original progression.
    assertFalse(clock.synchronizedToFms());
    for (int t = 44; t <= 46; t++) {
      clock.update(t + .6, true, true, false, true, 163 - t);
      assertEquals(t == 46, clock.synchronizedToFms());
    }
  }

  @Test void sustainedHalfSecondAndThreeQuarterSecondCountdownRacesCannotRequalifyShortWindows() {
    for (double interval : new double[] {.5, .75}) {
      var clock = new HubMatchClock();
      clock.update(23, true, true, false, true, 140);
      int beyondQuantization = interval == .5 ? 3 : 5;
      for (int i = 1; i <= 50; i++) {
        double local = 23 + interval * i;
        clock.update(local, true, true, false, true, 140 - i);
        if (i >= beyondQuantization) {
          assertFalse(clock.synchronizedToFms(), "cumulative anchor cannot reset on an inconsistent sample");
          assertTrue(HubActivity.arrivalIsActive(local, 1.2, java.util.Optional.of(true),
              clock.synchronizedToFms()));
        }
      }
      clock.update(24 + interval * 50, false, true, false, true, -1);
      clock.update(25 + interval * 50, true, true, false, true, 89);
      clock.update(26 + interval * 50, true, true, false, true, 88);
      clock.update(27 + interval * 50, true, true, false, true, 87);
      assertFalse(clock.synchronizedToFms(), "disconnect must not erase the original cumulative anchor");
    }
  }

}
