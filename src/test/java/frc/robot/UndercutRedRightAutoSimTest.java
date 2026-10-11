package frc.robot;

import org.junit.jupiter.api.Test;

/** Existing registered Right deep choice with Red alliance's real frame and field flip. */
class UndercutRedRightAutoSimTest {
  @Test
  void registeredRedRightDeepHuntsAndScoresBothPassesOnOurSide() throws Exception {
    TrenchBumpAutoSimTest.runRoutine(true, true);
  }
}
