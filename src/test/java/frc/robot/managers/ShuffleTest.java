package frc.robot.managers;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.conveyor.Conveyor;
import frc.robot.deploy.Deploy;
import frc.robot.feeder.Feeder;
import frc.robot.intake.Intake;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

/** The intake's shuffle while shooting: in to one length every time, out less far each stroke. */
class ShuffleTest {
  @Test
  void itComesInToTheSameLengthAndGoesOutLessEachTime() {
    assert HAL.initialize(500, 0);
    HopperManager hopper =
        new HopperManager(new Deploy(), new Intake(), new Conveyor(), new Feeder(), () -> false, () -> false);
    double in = hopper.shuffleLengthInches(0.0);
    assertEquals(7.5, in, 1e-9, "the first stroke is in, and not all the way: stowed is 5.0");
    double lastOut = Double.POSITIVE_INFINITY;
    for (int stroke = 0; stroke < 30; stroke++) {
      double length = hopper.shuffleLengthInches(stroke + 0.5);
      if (stroke % 2 == 0) {
        assertEquals(in, length, 1e-9, "every in stroke comes to the same length");
      } else {
        if (stroke == 1) {
          assertEquals(Deploy.MAX_LENGTH_INCHES, length, 1e-9, "the first time out is all the way");
        }
        assertTrue(length >= in && length <= Deploy.MAX_LENGTH_INCHES);
        assertTrue(length < lastOut || length == in, "each time out is shorter: " + length + " after " + lastOut);
        lastOut = length;
      }
    }
    assertEquals(in, lastOut, 1e-9, "and at the end it stays in");

    // A stow the driver asks for stops at that same length while there is Fuel in the hopper.
    assertEquals(5.0, hopper.stowTargetInches(false, false), 1e-9, "empty: all the way in");
    assertEquals(in, hopper.stowTargetInches(true, false), 1e-9, "Fuel aboard: not onto it");
    assertEquals(5.0, hopper.stowTargetInches(true, true), 1e-9, "an auto's stow is for the trench: all the way");
  }
}
