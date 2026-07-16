package frc.robot;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.generated.TunerConstants;
import org.junit.jupiter.api.Test;

/**
 * Guards the guard.
 *
 * <p>The point of {@code IS_PLACEHOLDER} is that nobody drives a real robot on 581's CANcoder
 * offsets. These tests exist so that safety net cannot be removed by accident — if someone deletes
 * the flag or flips it without regenerating {@link TunerConstants}, a test fails and says why.
 */
class PlaceholderGuardTest {
  @Test
  void placeholderFlagMatchesRealityOfTheFile() {
    // 581's practice-bot front-left magnet offset. If this exact value is still here, the file has
    // not been regenerated on 5805's chassis and IS_PLACEHOLDER must still be true.
    boolean stillHas581Offsets = TunerConstants.FrontLeft.EncoderOffset == -0.22119140625;

    if (stillHas581Offsets) {
      assertTrue(
          TunerConstants.IS_PLACEHOLDER,
          "TunerConstants still holds 581's CANcoder offsets but IS_PLACEHOLDER was set to false. "
              + "That disables the guard that keeps a real robot from driving on another team's "
              + "module zeros. Either re-run Tuner X on 5805's chassis, or set it back to true.");
    } else {
      assertFalse(
          TunerConstants.IS_PLACEHOLDER,
          "TunerConstants looks regenerated (581's offsets are gone) but IS_PLACEHOLDER is still "
              + "true, so the drivetrain will refuse to move on a real robot. Set it to false.");
    }
  }

  @Test
  void moduleGeometryIsPhysicallyPlausible() {
    // 581's comp constants put the modules at half the practice bot's positions — an 11 x 11.75 in
    // wheelbase, which is not a real robot. This catches a paste of the wrong Tuner X output.
    double xMeters = Math.abs(TunerConstants.FrontLeft.LocationX);
    double yMeters = Math.abs(TunerConstants.FrontLeft.LocationY);

    double xInches = xMeters / 0.0254;
    double yInches = yMeters / 0.0254;

    assertTrue(
        xInches > 8.0 && xInches < 18.0,
        "front-left module X is " + xInches + " in from centre — implausible for an FRC chassis");
    assertTrue(
        yInches > 8.0 && yInches < 18.0,
        "front-left module Y is " + yInches + " in from centre — implausible for an FRC chassis");
  }
}
