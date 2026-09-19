package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.WheelSetup.RotorKind;
import org.junit.jupiter.api.Test;

/** The wheel setup's arithmetic: how a hand turn names a motor and measures a ratio. */
class WheelSetupTest {

  @Test
  void aRotorIsNamedByHowFarItTurnedPerModuleTurn() {
    assertEquals(RotorKind.STEER, WheelSetup.rotorKind(12.1));
    assertEquals(RotorKind.STEER, WheelSetup.rotorKind(10.0));
    // Every X2 coupling (54/10, 54/11, 54/12), plus a little rolling from a wheel on the floor.
    for (double coupling : new double[] {5.4, 4.909, 4.5, 6.0}) {
      assertEquals(RotorKind.DRIVE, WheelSetup.rotorKind(coupling), "coupling " + coupling);
    }
    assertEquals(RotorKind.BYSTANDER, WheelSetup.rotorKind(0.02));
    assertEquals(RotorKind.BYSTANDER, WheelSetup.rotorKind(40.0));
    assertEquals(RotorKind.BYSTANDER, WheelSetup.rotorKind(Double.NaN));
  }

  @Test
  void aRatioIsAMagnitudeAndNeedsTheModuleToHaveTurned() {
    assertEquals(5.4, WheelSetup.ratio(-1.35, 0.25), 1e-12);
    assertTrue(Double.isNaN(WheelSetup.ratio(3.0, 0.0)));
  }

  @Test
  void aMeasuredCouplingNamesThePinion() {
    assertEquals(10, WheelSetup.impliedPinionTeeth(5.4));
    assertEquals(11, WheelSetup.impliedPinionTeeth(54.0 / 11.0));
    assertEquals(12, WheelSetup.impliedPinionTeeth(4.47));
    assertEquals(-1, WheelSetup.impliedPinionTeeth(Double.NaN));
  }

  @Test
  void encoderStepsTakeTheShortWayRoundTheSeam() {
    // -0.49 to +0.49 is not most of a turn forward; it is a fiftieth of a turn back across the seam.
    assertEquals(-0.02, WheelSetup.wrap(0.49 - (-0.49)), 1e-12);
    assertEquals(0.02, WheelSetup.wrap(-0.49 - 0.49), 1e-12);
    assertEquals(0.25, WheelSetup.wrap(0.25), 1e-12);
  }
}
