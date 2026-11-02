package frc.robot.drive;

import static org.junit.jupiter.api.Assertions.*;
import frc.lib.catalyst.autonomy.SharedControl;
import frc.robot.Constants;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.Test;

class IntakeFacingTest {
  @Test void manualYawWinsImmediatelyAndExplicitFacingReturnsWithoutPassiveSettling() {
    var control = new SharedControl(new SharedControl.Config());
    var face = IntakeFacing.proposal(Math.PI / 2, 0, 7.5, 5, 0);
    var turning = control.decide(1, new SharedControl.Driver(0, 1, -2, true), 0, -2,
        List.of(face), Optional.empty());
    assertEquals("DRIVER", turning.headingOwner());
    assertEquals(-2, turning.omega(), 1e-9);
    control.config().rampSeconds = IntakeFacing.rampSeconds(true, Math.PI / 2, false, false, false, .25);
    var released = control.decide(1.02, new SharedControl.Driver(0, 1, 0, false), 0, -2,
        List.of(face), Optional.empty());
    assertEquals("FACE", released.headingOwner(), "explicit LB does not wait for zero yaw rate");
    assertTrue(released.omega() > 0);
    assertEquals(1.0 / 6, released.authority(), 1e-9);
    assertEquals(5.0 / 6, released.omega(), 1e-9);
  }

  @Test void everyNonexclusiveFaceFrameRestoresTheNormalRamp() {
    assertEquals(.12, IntakeFacing.rampSeconds(true, 1, false, false, false, .25));
    assertEquals(.25, IntakeFacing.rampSeconds(false, 1, false, false, false, .25));
    assertEquals(.25, IntakeFacing.rampSeconds(true, Double.NaN, false, false, false, .25));
    assertEquals(.25, IntakeFacing.rampSeconds(true, 1, true, false, false, .25));
    assertEquals(.25, IntakeFacing.rampSeconds(true, 1, false, true, false, .25));
    assertEquals(.25, IntakeFacing.rampSeconds(true, 1, false, false, true, .25));
    assertEquals(.4, IntakeFacing.rampSeconds(false, 1, false, false, false, .4),
        "retain the captured normal configuration instead of baking in a library default");
  }

  @Test void aimAndAnEligibleBumpRetainHeadingPriority() {
    var control = new SharedControl(new SharedControl.Config());
    var face = IntakeFacing.proposal(Math.PI / 2, 0, 7.5, 5, 0);
    var aim = SharedControl.HeadingProposal.external("AIM", "shot");
    assertEquals("AIM", control.decide(0, new SharedControl.Driver(0, 1, 0, false), 0, 0,
        List.of(aim, face), Optional.empty()).headingOwner());
    control.reset();
    var bump = SharedControl.HeadingProposal.to("BUMP", 0, 7.5, 5, "bump");
    control.decide(0, new SharedControl.Driver(0, 1, 0, false), 0, 0,
        List.of(bump, face), Optional.empty());
    assertEquals("BUMP", control.decide(.32, new SharedControl.Driver(0, 1, 0, false), 0, 0,
        List.of(bump, face), Optional.empty()).headingOwner());
  }

  @Test void facingCannotKeepTheHigherPriorityBumpFromSettlingAfterManualYaw() {
    var control = new SharedControl(new SharedControl.Config());
    var bump = SharedControl.HeadingProposal.to("BUMP", 0, 7.5, 5, "bump");
    var face = IntakeFacing.proposal(Math.PI / 2, 0, 7.5, 5, 2, true);
    control.decide(0, new SharedControl.Driver(0, 1, 2, true), 0, 2,
        List.of(bump, face), Optional.empty());
    assertEquals("NONE", control.decide(.02, new SharedControl.Driver(0, 1, 0, false), 0, 2,
        List.of(bump, face), Optional.empty()).headingOwner());
    assertEquals("NONE", control.decide(.40, new SharedControl.Driver(0, 1, 0, false), 0, 2,
        List.of(bump, face), Optional.empty()).headingOwner(), "elapsed time alone is not settled yaw");
    assertEquals("BUMP", control.decide(.42, new SharedControl.Driver(0, 1, 0, false), 0, 0,
        List.of(bump, face), Optional.empty()).headingOwner());
  }

  @Test void passiveHoldKeepsItsSettlingGateAndDriverTranslationIsRetained() {
    var control = new SharedControl(new SharedControl.Config());
    var hold = SharedControl.HeadingProposal.hold("HOLD", 5, 2.5, "hold");
    control.decide(0, new SharedControl.Driver(1, 0, 2, true), 0, 2,
        List.of(hold), Optional.empty());
    var pending = control.decide(.02, new SharedControl.Driver(1, 0, 0, false), 0, 2,
        List.of(hold), Optional.empty());
    assertEquals("NONE", pending.headingOwner());
    assertEquals(1, pending.vx());
    assertEquals(0, pending.omega());
  }

  @Test void freshSignedRateBrakesAtTheTargetWhileInvalidFeedbackFallsBackConservatively() {
    var config = new SharedControl.Config(); config.rampSeconds = 0;
    var control = new SharedControl(config);
    for (double rate : new double[] {2, -2}) {
      var proposal = IntakeFacing.proposal(Math.PI / 2, Math.PI / 2, 7.5, 5, rate);
      var d = control.decide(0, new SharedControl.Driver(0, 0, 0, false), Math.PI / 2, rate,
          List.of(proposal), Optional.empty());
      assertEquals(-.20 * rate, d.omega(), 1e-9, "brake opposite the measured signed rotation");
      control.reset();
    }
    for (double rate : new double[] {Double.NaN, Double.POSITIVE_INFINITY}) {
      var fallback = IntakeFacing.proposal(1, 0, 7.5, 5, rate);
      assertEquals(5, fallback.kP()); assertEquals(4, fallback.maxRateRadps());
      assertEquals(1, fallback.targetRad());
      var lowerKnobs = IntakeFacing.proposal(1, 0, 2, 1, rate);
      assertEquals(2, lowerKnobs.kP()); assertEquals(1, lowerKnobs.maxRateRadps());
    }
    assertEquals(0, IntakeFacing.proposal(1, 0, 0, 5, 2).kP(), "zero gain still disables turning");
  }

  @Test void dampingCannotFlipTheShortestTurnAtEitherOppositeHeadingBoundary() {
    for (double heading : new double[] {0, 2.8, -2.8}) {
      for (double sign : new double[] {-1, 1}) {
        var config = new SharedControl.Config(); config.rampSeconds = 0;
        var control = new SharedControl(config);
        double target = heading + sign * (Math.PI - .05);
        double yaw = -sign * 4;
        var proposal = IntakeFacing.proposal(target, heading, 7.5, 5, yaw);
        var d = control.decide(0, new SharedControl.Driver(0, 0, 0, false), heading, yaw,
            List.of(proposal), Optional.empty());
        assertEquals(sign * 5, d.omega(), 1e-9, "preserve original wrapped-error branch under damping");
      }
    }
  }

  @Test void facingUsesTheShortestWrappedTurnAndRemainsBounded() {
    var config = new SharedControl.Config();
    config.rampSeconds = 0;
    var control = new SharedControl(config);
    var face = IntakeFacing.proposal(Math.toRadians(-179), Math.toRadians(179), Constants.Driving.FACE_TRAVEL_KP,
        Constants.Driving.FACE_TRAVEL_MAX_RATE_RADPS, 0);
    var d = control.decide(0, new SharedControl.Driver(0, 0, 0, false), Math.toRadians(179), 0,
        List.of(face), Optional.empty());
    assertTrue(d.omega() > 0 && d.omega() < 1, "two degrees across wrap, not 358 degrees");
    d = control.decide(.02, new SharedControl.Driver(0, 0, 0, false), 0, 0,
        List.of(IntakeFacing.proposal(Math.PI, 0, 7.5, 5, 0)), Optional.empty());
    assertTrue(Math.abs(d.omega()) <= 5);
  }
}
