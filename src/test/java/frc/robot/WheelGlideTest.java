package frc.robot;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/** An auto's glide coasts only through auto and its gap into teleop, and never in teleop. */
class WheelGlideTest {
  @Test
  void glideCoastsThroughAutoAndTheGapButNeverInTeleop() {
    assertTrue(WheelSetup.gliding(true, true, false, 10, 10), "during the auto that asked");
    assertTrue(WheelSetup.gliding(true, false, false, 12, 10), "disabled in the gap after it");
    assertFalse(WheelSetup.gliding(true, false, true, 12, 10), "teleop always brakes");
    assertFalse(WheelSetup.gliding(true, false, false, 10 + WheelSetup.GLIDE_AFTER_AUTO_S + .1, 10),
        "a robot left disabled after auto brakes again");
    assertFalse(WheelSetup.gliding(false, true, false, 10, 10), "no glide unless an auto asked");
  }
}
