package frc.robot.hub;

import static org.junit.jupiter.api.Assertions.assertEquals;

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
}
