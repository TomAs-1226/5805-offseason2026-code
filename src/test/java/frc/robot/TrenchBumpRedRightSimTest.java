package frc.robot;
import org.junit.jupiter.api.Test;
/** Separate JVM so native swerve/HAL state cannot carry between alliance runs. */
class TrenchBumpRedRightSimTest {
  @Test void redRightDeepRoutineDrivesBothSweepsAndFeeds() throws Exception {
    TrenchBumpAutoSimTest.runRoutine(true, true);
  }
}
