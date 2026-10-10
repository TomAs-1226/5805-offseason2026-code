package frc.robot.drive;

import static org.junit.jupiter.api.Assertions.*;
import frc.lib.catalyst.autonomy.VelocityLimiter;
import org.junit.jupiter.api.Test;

class DriverVelocityTest {
  @Test void fullStickBehindAScoringCapDoesNotDelayAStrafeReversal() {
    var limiter = new VelocityLimiter();
    for (int i = 0; i < 100; i++) DriverVelocity.limit(limiter, .02, 0, 5, 9, 10, .75);
    assertEquals(.75, limiter.velocity()[1], 1e-9);
    double[] command = null;
    for (int i = 0; i < 5; i++) {
      command = DriverVelocity.limit(limiter, .02, 0, -5, 9, 10, .75);
      assertTrue(Math.hypot(command[0], command[1]) <= .75 + 1e-9);
    }
    assertTrue(command[1] < 0, "reversal starts within 100 ms at the allowed speed, not after braking from 5 m/s");
  }

  @Test void enteringAShootingCapRemovesHiddenSpeedAndReleasingItStillRamps() {
    var limiter = new VelocityLimiter();
    limiter.reset(3, 4);
    double[] capped = DriverVelocity.limit(limiter, .02, 3, 4, 9, 10, .75);
    assertEquals(.75, Math.hypot(capped[0], capped[1]), 1e-9);
    double[] released = DriverVelocity.limit(limiter, .02, 3, 4, 9, 10, Double.POSITIVE_INFINITY);
    assertEquals(.93, Math.hypot(released[0], released[1]), 1e-9,
        "cap release must ramp from the sent command, not restore the hidden 5 m/s");
  }

  @Test void uncappedDrivingRetainsTheExistingVectorBrakeAndAccelerationLimits() {
    var limited = new VelocityLimiter();
    var original = new VelocityLimiter();
    limited.reset(0, 4);
    original.reset(0, 4);
    for (int i = 0; i < 70; i++) {
      assertArrayEquals(original.limit(.02, 0, -4, 9, 10),
          DriverVelocity.limit(limited, .02, 0, -4, 9, 10, Double.POSITIVE_INFINITY), 1e-9);
    }
  }
}
