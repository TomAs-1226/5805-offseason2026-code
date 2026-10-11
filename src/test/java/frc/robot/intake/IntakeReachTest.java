package frc.robot.intake;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

class IntakeReachTest {
  @Test void neitherAStickAloneNorLeftWithIntakeSelectsExtraReach() {
    var reach = new IntakeReach();
    reach.request(false, true, true);
    reach.request(true, true, false);
    assertEquals(0, reach.extraInches());
  }
  @Test void releasingClicksOrIntakeKeepsReachUntilReset() {
    var reach = new IntakeReach();
    reach.request(true, false, true);
    assertEquals(.10, reach.extraInches());
    reach.request(true, false, false);
    reach.request(false, false, false);
    reach.request(true, false, false);
    assertEquals(.10, reach.extraInches());
    reach.reset();
    assertEquals(0, reach.extraInches());
    assertEquals(0, new IntakeReach().extraInches(), "program restart has no persisted reach");
  }
  @Test void bothClicksEscalateWithoutButtonReleaseDowngradingOrRepeatAccumulation() {
    var reach = new IntakeReach();
    reach.request(true, false, true);
    reach.request(true, true, true);
    for (int i = 0; i < 100; i++) reach.request(true, false, true);
    assertEquals(.20, reach.extraInches());
    assertEquals(2, reach.level());
  }
}
