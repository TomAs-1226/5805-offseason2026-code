package frc.robot;

import frc.robot.autos.AutoRoutines;
import org.junit.jupiter.api.Test;

/** Separate JVM so native swerve/HAL state cannot carry between runs: the Right bump start on Red. */
class BumpStartRightRedSimTest {
  @Test
  void rightOnRed() throws Exception {
    TrenchPreloadAutoSimTest.run(AutoRoutines.Routine.RIGHT_BUMP_START, true, true, false);
  }
}
