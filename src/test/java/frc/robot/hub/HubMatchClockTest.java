package frc.robot.hub;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

class HubMatchClockTest {
  @Test void aMidMatchRestartUsesValidFmsTimeInsteadOfRestartingTheShifts() {
    var clock = new HubMatchClock();
    assertEquals(113, clock.update(23, true, true, false, true, 50), 1e-9);
    assertTrue(clock.synchronizedToFms());
    assertEquals(113.2, clock.update(23.2, true, true, false, true, 50), 1e-9);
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
}
