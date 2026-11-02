package frc.robot;

import org.junit.jupiter.api.Test;

/** Separate JVM so native swerve/HAL state cannot carry between runs: the Right routine on Red. */
class TrenchPreloadRightRedSimTest {
  @Test
  void rightOnRed() throws Exception {
    TrenchPreloadAutoSimTest.run(true, true);
  }
}
