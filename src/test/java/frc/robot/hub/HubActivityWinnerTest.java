package frc.robot.hub;

import static org.junit.jupiter.api.Assertions.*;
import org.wpilib.driverstation.Alliance;

import frc.robot.hub.HubActivity.Winner;
import frc.robot.hub.HubActivity.WinnerSource;
import java.util.Optional;
import org.junit.jupiter.api.Test;

class HubActivityWinnerTest {

  private static Winner resolve(String data, boolean red, boolean sim) {
    return HubActivity.resolveWinner(Optional.ofNullable(data), red, sim, true);
  }

  @Test
  void theFieldsMessageNamesTheAllianceThatWon() {
    assertEquals(new Winner(Optional.of(true), WinnerSource.FMS), resolve("R", true, false));
    assertEquals(new Winner(Optional.of(false), WinnerSource.FMS), resolve("R", false, false));
    assertEquals(new Winner(Optional.of(true), WinnerSource.FMS), resolve("B", false, false));
    assertEquals(new Winner(Optional.of(false), WinnerSource.FMS), resolve("b", true, false));
  }

  @Test
  void onTheRobotNobodyKnowingIsUnknownNotAGuess() {
    // The old code answered DefaultWonAuto (true) here, which inverts the hub gate after a lost auto.
    assertEquals(new Winner(Optional.empty(), WinnerSource.UNKNOWN), resolve("", true, false));
    assertEquals(new Winner(Optional.empty(), WinnerSource.UNKNOWN), resolve(null, false, false));
    assertEquals(WinnerSource.UNKNOWN, resolve("X", false, false).source(), "an unknown letter");
  }

  @Test
  void simulationStillUsesTheToggle() {
    assertEquals(new Winner(Optional.of(true), WinnerSource.SIM_DEFAULT), resolve("", true, true));
    assertEquals(
        new Winner(Optional.of(false), WinnerSource.SIM_DEFAULT),
        HubActivity.resolveWinner(Optional.empty(), true, true, false));
  }
  @Test void malformedOrRetainedUnattachedDataAndMissingAllianceAreUnknown() {
    for (String data : new String[] {"RED", "Rgarbage", "B?", "RB", "", "?"}) {
      assertEquals(WinnerSource.UNKNOWN, HubActivity.resolveWinner(Optional.of(data),
          Optional.of(Alliance.RED), true, false, true).source());
    }
    assertEquals(WinnerSource.UNKNOWN, HubActivity.resolveWinner(Optional.of("R"),
        Optional.of(Alliance.RED), false, false, true).source());
    assertEquals(WinnerSource.UNKNOWN, HubActivity.resolveWinner(Optional.of("R"),
        Optional.empty(), true, false, true).source());
    assertEquals(new Winner(Optional.of(false), WinnerSource.FMS), HubActivity.resolveWinner(
        Optional.of(" R "), Optional.of(Alliance.BLUE), true, false, true));
  }

  @Test void winnerOrAllianceContradictionFailsOpenUntilANewMatchReset() {
    var consistency = new HubActivity.WinnerConsistency();
    Winner redWon = new Winner(Optional.of(true), WinnerSource.FMS);
    Winner redLost = new Winner(Optional.of(false), WinnerSource.FMS);
    assertEquals(redWon, consistency.accept(redWon, Optional.of(Alliance.RED)));
    for (int i = 0; i < 100; i++)
      assertEquals(redWon, consistency.accept(redWon, Optional.of(Alliance.RED)),
          "a legitimate once-per-match winner remains static");
    assertEquals(WinnerSource.UNKNOWN, consistency.accept(redLost, Optional.of(Alliance.RED)).source());
    assertTrue(consistency.contradicted());
    assertEquals(WinnerSource.UNKNOWN, consistency.accept(redWon, Optional.of(Alliance.RED)).source());
    assertTrue(HubActivity.arrivalIsActive(40, 1.2, Optional.empty(), true));
    consistency.reset();
    assertFalse(consistency.contradicted());
    assertEquals(redLost, consistency.accept(redLost, Optional.of(Alliance.RED)));
    assertEquals(WinnerSource.UNKNOWN, consistency.accept(redLost, Optional.of(Alliance.BLUE)).source(),
        "a changing alliance cannot reinterpret the existing winner mid-match");
  }

  @Test void temporaryMissingWinnerDoesNotEraseTheFirstWinnerOrInventAContradiction() {
    var consistency = new HubActivity.WinnerConsistency();
    Winner known = new Winner(Optional.of(true), WinnerSource.FMS);
    Winner unknown = new Winner(Optional.empty(), WinnerSource.UNKNOWN);
    consistency.accept(known, Optional.of(Alliance.RED));
    assertEquals(unknown, consistency.accept(unknown, Optional.empty()));
    assertFalse(consistency.contradicted());
    assertEquals(known, consistency.accept(known, Optional.of(Alliance.RED)));
  }
  @Test void preMatchAutoAndDisconnectedResultsCannotBeLatchedAsTheCurrentWinner() {
    var consistency = new HubActivity.WinnerConsistency();
    Winner old = new Winner(Optional.of(true), WinnerSource.FMS);
    for (Winner ignored : new Winner[] {
        HubActivity.winnerForCurrentPeriod(old, true, false, 10),
        HubActivity.winnerForCurrentPeriod(old, false, true, 40),
        HubActivity.winnerForCurrentPeriod(old, true, true, Double.NaN),
        HubActivity.winnerForCurrentPeriod(old, true, true, 22.9)}) {
      assertEquals(WinnerSource.UNKNOWN, ignored.source());
      consistency.accept(ignored, Optional.of(Alliance.RED));
    }
    Winner actual = new Winner(Optional.of(false), WinnerSource.FMS);
    assertEquals(actual, consistency.accept(HubActivity.winnerForCurrentPeriod(actual, true, true, 23),
        Optional.of(Alliance.RED)));
    assertFalse(consistency.contradicted(), "ignored retained pre-match data is not a contradictory winner");
  }

  @Test void everyMissingAuthorityFailsOpenAndOnlyExplicitSimulationBypassesFmsClockTrust() {
    Winner known = new Winner(Optional.of(true), WinnerSource.FMS);
    Optional<Alliance> red = Optional.of(Alliance.RED);
    assertTrue(HubActivity.reliableSchedule(true, true, true, false, red, known, true, false));
    boolean[] unreliable = {
        HubActivity.reliableSchedule(false, true, true, false, red, known, true, false),
        HubActivity.reliableSchedule(true, false, true, false, red, known, true, false),
        HubActivity.reliableSchedule(true, true, false, false, red, known, true, false),
        HubActivity.reliableSchedule(true, true, true, false, Optional.empty(), known, true, false),
        HubActivity.reliableSchedule(true, true, true, false, red, known, false, false),
        HubActivity.reliableSchedule(true, true, true, false, red, known, true, true),
        HubActivity.reliableSchedule(true, true, true, false, red,
            new Winner(Optional.empty(), WinnerSource.UNKNOWN), true, false)};
    for (boolean reliable : unreliable) {
      assertFalse(reliable);
      assertTrue(HubActivity.arrivalIsActive(40, 1.2, known.wonAuto(), reliable));
    }
    assertTrue(HubActivity.reliableSchedule(true, true, false, true, Optional.empty(),
        new Winner(Optional.of(true), WinnerSource.SIM_DEFAULT), false, false));
  }
}
