package frc.robot.hub;

import static org.junit.jupiter.api.Assertions.assertEquals;

import frc.robot.hub.HubActivity.Winner;
import frc.robot.hub.HubActivity.WinnerSource;
import java.util.Optional;
import org.junit.jupiter.api.Test;

class HubActivityWinnerTest {

  private static Winner resolve(String data, boolean red, Optional<Boolean> operator, boolean sim) {
    return HubActivity.resolveWinner(Optional.ofNullable(data), red, operator, sim, true);
  }

  @Test
  void theFieldsMessageNamesTheAllianceThatWon() {
    assertEquals(new Winner(Optional.of(true), WinnerSource.FMS), resolve("R", true, Optional.empty(), false));
    assertEquals(new Winner(Optional.of(false), WinnerSource.FMS), resolve("R", false, Optional.empty(), false));
    assertEquals(new Winner(Optional.of(true), WinnerSource.FMS), resolve("B", false, Optional.empty(), false));
    assertEquals(new Winner(Optional.of(false), WinnerSource.FMS), resolve("b", true, Optional.empty(), false));
  }

  @Test
  void theFieldOutranksTheOperator() {
    assertEquals(WinnerSource.FMS, resolve("B", true, Optional.of(true), false).source());
    assertEquals(Optional.of(false), resolve("B", true, Optional.of(true), false).wonAuto());
  }

  @Test
  void withNoMessageTheOperatorsAnswerStands() {
    assertEquals(new Winner(Optional.of(false), WinnerSource.OPERATOR), resolve("", true, Optional.of(false), false));
    assertEquals(new Winner(Optional.of(true), WinnerSource.OPERATOR), resolve(null, false, Optional.of(true), false));
    assertEquals(WinnerSource.OPERATOR, resolve("X", false, Optional.of(true), false).source(), "an unknown letter");
  }

  @Test
  void onTheRobotNobodyKnowingIsUnknownNotAGuess() {
    // The old code answered DefaultWonAuto (true) here, which inverts the hub gate after a lost auto.
    assertEquals(new Winner(Optional.empty(), WinnerSource.UNKNOWN), resolve("", true, Optional.empty(), false));
    assertEquals(new Winner(Optional.empty(), WinnerSource.UNKNOWN), resolve(null, false, Optional.empty(), false));
  }

  @Test
  void simulationStillUsesTheToggle() {
    assertEquals(new Winner(Optional.of(true), WinnerSource.SIM_DEFAULT), resolve("", true, Optional.empty(), true));
    assertEquals(
        new Winner(Optional.of(false), WinnerSource.SIM_DEFAULT),
        HubActivity.resolveWinner(Optional.empty(), true, Optional.empty(), true, false));
  }
}
