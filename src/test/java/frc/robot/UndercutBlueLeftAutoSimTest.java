package frc.robot;

import org.junit.jupiter.api.Test;

/** Existing registered Left deep choice, revised to stay below the partner corridor. */
class UndercutBlueLeftAutoSimTest {
  @Test
  void registeredLeftDeepHuntsAndScoresBothPassesOnOurSide() throws Exception {
    TrenchBumpAutoSimTest.runRoutine(false, false);
  }
}
