package frc.robot;

import org.junit.jupiter.api.Test;

/** Separate JVM so native swerve/HAL state cannot carry between runs: the Right wide dash on Red. */
class WideDashRightRedSimTest {
  @Test
  void rightOnRed() throws Exception {
    WideDashAutoSimTest.run(true, true);
  }
}
