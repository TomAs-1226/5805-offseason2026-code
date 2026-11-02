package frc.robot;
import org.junit.jupiter.api.Test;
/** Separate JVM: the Right routine on Blue, to compare against the mirrored Left run. */
class TrenchBumpBlueRightSimTest {
  @Test void blueRightDeepRoutineDrivesBothSweepsAndFeeds() throws Exception {
    TrenchBumpAutoSimTest.runRoutine(true, false);
  }
}
