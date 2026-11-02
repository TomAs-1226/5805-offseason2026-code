package frc.robot.hub;

import static org.junit.jupiter.api.Assertions.*;
import java.util.Optional;
import org.junit.jupiter.api.Test;

class HubActivityArrivalTest {
  @Test void calculatedFlightTimeOpensAtArrivalNotTwoSecondsBeforeIt() {
    assertFalse(HubActivity.arrivalIsActive(56.70, 1.29, Optional.of(true)));
    assertTrue(HubActivity.arrivalIsActive(56.71, 1.29, Optional.of(true)));
    assertFalse(HubActivity.arrivalIsActive(55.0, 1.3, Optional.of(true)),
        "the former ±2s OR window wasted balls before the shift");
  }

  @Test void farAndNearShotsHaveDifferentLaunchWindows() {
    assertFalse(HubActivity.arrivalIsActive(56.65, 1.167, Optional.of(true)));
    assertTrue(HubActivity.arrivalIsActive(56.65, 1.498, Optional.of(true)));
  }

  @Test void deactivationClosesOnArrivalEvenWhileTheHubIsStillActive() {
    assertTrue(HubActivity.arrivalIsActive(81.7, 1.29, Optional.of(true)));
    assertFalse(HubActivity.arrivalIsActive(81.71, 1.29, Optional.of(true)));
    assertTrue(FmsUtil.isHubActive(81.71, true), "hub itself has not deactivated yet");
  }

  @Test void bothAutoWinnerSchedulesAndEndgameAreRespected() {
    assertTrue(HubActivity.arrivalIsActive(31.8, 1.2, Optional.of(false)));
    assertFalse(HubActivity.arrivalIsActive(31.8, 1.2, Optional.of(true)));
    assertTrue(HubActivity.arrivalIsActive(131.8, 1.2, Optional.of(false)));
    assertTrue(HubActivity.arrivalIsActive(131.8, 1.2, Optional.of(true)));
    assertFalse(HubActivity.arrivalIsActive(162, 1.2, Optional.of(true)));
  }

  @Test void missingFmsWinnerDoesNotInventTheWrongAllianceSchedule() {
    assertTrue(HubActivity.arrivalIsActive(40, 1.2, Optional.empty()));
    assertTrue(HubActivity.arrivalIsActive(65, 1.2, Optional.empty()));
  }

  @Test void unknownNonFmsPracticeDoesNotAcquireAMatchEndTimer() {
    assertTrue(HubActivity.arrivalIsActive(164, 1.2, Optional.empty()));
    assertTrue(HubActivity.arrivalIsActive(900, 1.2, Optional.empty(), false));
    assertTrue(HubActivity.arrivalIsActive(164, 1.2, Optional.empty(), true),
        "a clock alone cannot authorize a veto without the winner");
    assertFalse(HubActivity.arrivalIsActive(164, 1.2, Optional.of(true)),
        "known simulated schedule retains its tested match-end cutoff");
  }

  @Test void retainedWinnerDataCannotEndUnattachedPracticeWithoutAMatchClock() {
    assertTrue(HubActivity.arrivalIsActive(900, 1.2, Optional.of(true), false));
    assertTrue(HubActivity.arrivalIsActive(900, 1.2, Optional.of(false), false));
    assertFalse(HubActivity.arrivalIsActive(900, 1.2, Optional.of(true), true));
    assertFalse(HubActivity.arrivalIsActive(900, 1.2, Optional.of(false), true));
    assertTrue(HubActivity.arrivalIsActive(40, 1.2, Optional.of(true), false),
        "retained winner without a reliable current schedule cannot veto any shot");
    assertTrue(HubActivity.arrivalIsActive(65, 1.2, Optional.of(true), false));
  }

  @Test void invalidTimingCannotStrandShootingBecauseTheTimingVetoFailsOpen() {
    for (double invalid : new double[] {Double.NaN, Double.POSITIVE_INFINITY, -1}) {
      assertTrue(HubActivity.arrivalIsActive(invalid, 1.2, Optional.of(true)));
      assertTrue(HubActivity.arrivalIsActive(40, invalid, Optional.of(true)));
    }
    assertTrue(HubActivity.arrivalIsActive(40, 9, Optional.of(true)));
  }
  @Test void onlyAReliableKnownScheduleCanWaitForTheShift() {
    assertTrue(HubActivity.arrivalIsActive(40, 1.2, Optional.of(true), false));
    assertTrue(HubActivity.arrivalIsActive(40, 1.2, Optional.empty(), true));
    assertFalse(HubActivity.arrivalIsActive(40, 1.2, Optional.of(true), true));
    assertTrue(HubActivity.arrivalIsActive(56.81, 1.2, Optional.of(true), true));
    assertTrue(HubActivity.arrivalIsActive(40, Double.NaN, Optional.of(true), true));
  }
}
