package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.Placeholders.Kind;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * Guards the guard.
 *
 * <p>The point of the placeholder registry is that nobody drives a real robot on unmeasured wheel
 * zeros or an unconfirmed CAN plan. These tests exist so that safety net cannot be removed by
 * accident - if someone replaces a drivetrain placeholder with a bare number without measuring it,
 * or deletes the guard, a test says why that matters.
 */
class PlaceholderGuardTest {
  @Test
  void theGuardFollowsTheDrivetrainPlaceholdersThatAreLeft() {
    List<Placeholders.Entry> left = Constants.placeholderEntries();
    boolean drivetrainUnmeasured = left.stream().anyMatch(e -> e.kind() != Kind.OTHER);
    DriveGuard.Verdict onTheRobot = DriveGuard.check(DriveGuard.Use.DRIVE, left, true);

    if (drivetrainUnmeasured) {
      assertFalse(onTheRobot.allowed(),
          "drivetrain constants are still placeholders but the guard would let a real robot drive: "
              + onTheRobot.blocking());
      assertTrue(onTheRobot.message().contains("held still"), onTheRobot.message());
    } else {
      assertTrue(onTheRobot.allowed(),
          "every drivetrain constant is measured but the guard still refuses: " + onTheRobot.message());
    }
  }

  @Test
  void anUnzeroedWheelIsAPlaceholderUntilItIsStored() {
    // The fallback offset is 0.0, which is a valid-looking number: only the registry says it is not
    // a measurement. If the stored file has this robot's zeros, they are not placeholders at all.
    for (String key : TunerConstants.OFFSET_KEYS) {
      assertEquals(!Constants.isStored(key), Constants.isPlaceholder(key), key);
    }
  }

  @Test
  void simulationDrivesButStillSaysWhatTheRobotWouldRefuse() {
    DriveGuard.Verdict inSim = DriveGuard.check(DriveGuard.Use.DRIVE, Constants.placeholderEntries(), false);
    assertTrue(inSim.allowed());
    if (!inSim.blocking().isEmpty()) {
      assertTrue(inSim.message().startsWith("Simulation drives anyway"), inSim.message());
    }
  }

  @Test
  void moduleGeometryIsPhysicallyPlausible() {
    // 581's comp constants put the modules at half the practice bot's positions - an 11 x 11.75 in
    // wheelbase, which is not a real robot. This catches a paste of the wrong numbers.
    double xMeters = Math.abs(TunerConstants.FrontLeft.LocationX);
    double yMeters = Math.abs(TunerConstants.FrontLeft.LocationY);

    double xInches = xMeters / 0.0254;
    double yInches = yMeters / 0.0254;

    assertTrue(
        xInches > 8.0 && xInches < 18.0,
        "front-left module X is " + xInches + " in from centre - implausible for an FRC chassis");
    assertTrue(
        yInches > 8.0 && yInches < 18.0,
        "front-left module Y is " + yInches + " in from centre - implausible for an FRC chassis");
  }
}
