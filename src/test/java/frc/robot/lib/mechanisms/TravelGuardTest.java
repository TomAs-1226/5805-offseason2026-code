package frc.robot.lib.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.lib.mechanisms.TravelGuard.Boot;
import frc.robot.lib.mechanisms.TravelGuard.HandTravel;
import frc.robot.lib.mechanisms.TravelGuard.Retry;
import frc.robot.lib.mechanisms.TravelGuard.StallCutout;
import org.junit.jupiter.api.Test;

class TravelGuardTest {

  // The intake, in the code's inches: resting on its inner end at 4.85, fully out at 11.95.
  private static final double REST = 4.85;
  private static final double FAR = 11.95;

  @Test
  void aControllerThatHasJustPoweredUpIsTakenAsRestingOnItsStop() {
    // A Talon counts from within a rotor turn of zero when it powers up: 0.6 in here, far outside 4.85..11.95.
    assertEquals(Boot.SEED_AT_REST, TravelGuard.bootZero(0.0, REST, FAR, 0.4));
    assertEquals(Boot.SEED_AT_REST, TravelGuard.bootZero(0.6, REST, FAR, 0.4));
    assertEquals(Boot.SEED_AT_REST, TravelGuard.bootZero(-0.6, REST, FAR, 0.4));
    assertEquals(Boot.SEED_AT_REST, TravelGuard.bootZero(Double.NaN, REST, FAR, 0.4), "no reading at all");
  }

  @Test
  void aControllerThatKeptItsCountThroughACodeRestartKeepsIt() {
    // The robot code restarted with the intake out: assuming "stowed" here would over-extend it by the
    // whole travel on the next extension. The count is still right, and it stands.
    assertEquals(Boot.KEEP_COUNT, TravelGuard.bootZero(11.8, REST, FAR, 0.4));
    assertEquals(Boot.KEEP_COUNT, TravelGuard.bootZero(8.0, REST, FAR, 0.4));
    assertEquals(Boot.KEEP_COUNT, TravelGuard.bootZero(4.85, REST, FAR, 0.4), "resting on the stop, count kept");
    assertEquals(Boot.KEEP_COUNT, TravelGuard.bootZero(4.6, REST, FAR, 0.4), "a little past the end is still it");
  }

  @Test
  void aCountOutsideTheTravelIsNotBelieved() {
    assertEquals(Boot.SEED_AT_REST, TravelGuard.bootZero(13.0, REST, FAR, 0.4));
    assertEquals(Boot.SEED_AT_REST, TravelGuard.bootZero(4.0, REST, FAR, 0.4));
    // The hood: down at 11 degrees, up at 45; a fresh controller reads within 3 degrees of zero.
    assertEquals(Boot.SEED_AT_REST, TravelGuard.bootZero(2.9, 11.0, 45.0, 2.0));
    assertEquals(Boot.KEEP_COUNT, TravelGuard.bootZero(30.0, 11.0, 45.0, 2.0));
    // The ends may be given either way round.
    assertEquals(Boot.KEEP_COUNT, TravelGuard.bootZero(30.0, 45.0, 11.0, 2.0));
  }

  @Test
  void theHandTravelIsTheLowestAndHighestReadingWhicheverCameFirst() {
    HandTravel t = new HandTravel();
    assertEquals(0.0, t.travel());
    assertFalse(t.plausible(1.0, 100.0), "never touched");
    for (double r : new double[] {3.2, 3.2, 5.0, 9.9, 14.1, 14.1, 12.0, 3.25, Double.NaN, 3.3}) {
      t.add(r);
    }
    assertEquals(3.2, t.min(), 1e-12);
    assertEquals(14.1, t.max(), 1e-12);
    assertEquals(10.9, t.travel(), 1e-12);
    assertEquals(9, t.samples(), "the reading that is not a number is not counted");
    assertTrue(t.plausible(5.0, 20.0));
    assertFalse(t.plausible(12.0, 20.0), "shorter than this mechanism can be: it was not moved end to end");
    assertFalse(t.plausible(1.0, 8.0), "longer than this mechanism can be");

    assertEquals(HandTravel.Start.LOW_END, t.start(), "it began at the low end and was moved up");

    HandTravel downward = new HandTravel();
    downward.add(-2.0);
    downward.add(-9.5);
    assertEquals(7.5, downward.travel(), 1e-12, "a count that runs negative measures the same");
    assertEquals(HandTravel.Start.HIGH_END, downward.start(),
        "and says so: moved away from where it started, the count went down");

    HandTravel middle = new HandTravel();
    for (double r : new double[] {5.0, 0.0, 10.0}) {
      middle.add(r);
    }
    assertEquals(HandTravel.Start.BETWEEN, middle.start(), "started part-way: the start says nothing");
    assertEquals(HandTravel.Start.BETWEEN, new HandTravel().start());
  }

  @Test
  void aStallIsPushingWithNothingMovingForLongEnough() {
    StallCutout cut = new StallCutout(0.5, 15.0, 0.25);
    // Launching from rest: high current, no speed yet, for a loop or two. Not a stall.
    assertFalse(cut.update(0.00, true, 0.0, 40.0));
    assertFalse(cut.update(0.02, true, 0.2, 40.0));
    assertFalse(cut.update(0.04, true, 2.0, 30.0), "it is moving");
    // Against a stop: current, no motion.
    assertFalse(cut.update(1.00, true, 0.0, 25.0));
    assertFalse(cut.update(1.20, true, 0.1, 25.0));
    assertTrue(cut.update(1.25, true, 0.0, 25.0), "a quarter of a second of it");
    assertTrue(cut.update(1.27, true, 0.0, 25.0), "and it stays tripped while it lasts");
    // Anything that breaks it starts the time again.
    assertFalse(cut.update(1.29, true, 3.0, 25.0));
    assertFalse(cut.update(1.31, true, 0.0, 25.0));
    assertFalse(cut.update(1.40, false, 0.0, 25.0), "not asked to move: holding against a load is not a stall");
    assertFalse(cut.update(1.50, true, 0.0, 5.0), "no current: it is simply there, or switched off");
  }

  @Test
  void theSignsOfSpeedAndCurrentDoNotMatterAndBadNumbersNeverTrip() {
    StallCutout cut = new StallCutout(0.5, 15.0, 0.1);
    assertFalse(cut.update(0.0, true, -0.1, -20.0));
    assertTrue(cut.update(0.1, true, -0.1, -20.0), "retracting stalls the same way");
    cut.reset();
    assertFalse(cut.update(0.2, true, Double.NaN, 20.0));
    assertFalse(cut.update(0.4, true, 0.0, Double.NaN));
    assertFalse(cut.update(Double.NaN, true, 0.0, 20.0));
  }

  @Test
  void afterAStallItHoldsThenTriesAgainLaterAndLater() {
    Retry retry = new Retry(1.0, 16.0);
    assertFalse(retry.holding(0.0), "nothing has stalled");
    retry.stalled(10.0);
    assertTrue(retry.holding(10.5));
    assertFalse(retry.holding(11.0), "a second on, it may try again");
    retry.stalled(11.3);
    assertTrue(retry.holding(13.2), "the second stall in a row holds two seconds");
    assertFalse(retry.holding(13.3));
    retry.stalled(13.6);
    assertTrue(retry.holding(17.5), "the third, four");
    retry.stalled(20.0);
    retry.stalled(30.0);
    retry.stalled(50.0);
    assertEquals(6, retry.stalls());
    assertTrue(retry.holding(65.9), "and never longer than sixteen");
    assertFalse(retry.holding(66.0));
    // A move that arrives makes the next stall a first one again.
    retry.arrived();
    assertEquals(0, retry.stalls());
    assertFalse(retry.holding(66.0));
    retry.stalled(70.0);
    assertFalse(retry.holding(71.0), "one second again");
  }
}
