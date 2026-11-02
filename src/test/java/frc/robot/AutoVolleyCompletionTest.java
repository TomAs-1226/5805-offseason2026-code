package frc.robot;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

class AutoVolleyCompletionTest {
  @Test void emptyReadingsBeforeAnyFeedingCannotEndTheVolleyEarly() {
    // The 0ab6d7f field log showed the empty-at-entry shortcut abandoning a loaded volley.
    var completion = new AutoVolleyCompletion();
    for (int i = 0; i < 100; i++)
      assertFalse(completion.finished(i * .02, 0, .6, 2, false, true, false),
          "a bulk sensor reading empty before feeding cannot skip the volley");
    assertTrue(completion.finished(2, 0, .6, 2, false, true, false), "the maximum still ends it");
  }

  @Test void anyObservedFuelCancelsEmptyAtEntrySkippingAndRequiresActualFeeding() {
    var completion = new AutoVolleyCompletion();
    for (int i = 0; i < 10; i++)
      assertFalse(completion.finished(i * .02, 0, .6, 2, false, true, false));
    assertFalse(completion.finished(.20, 0, .6, 2, false, true, true));
    for (int i = 11; i < 60; i++)
      assertFalse(completion.finished(i * .02, 0, .6, 2, false, true, false),
          "a loaded volley cannot claim empty just because readiness has not opened");
    for (int i = 60; i < 90; i++)
      assertFalse(completion.finished(i * .02, 0, .6, 2, true, true, false));
    assertTrue(completion.finished(1.82, 0, .6, 2, true, true, false));
  }

  @Test void missingRangeAndReadinessPauseCannotClaimEmptyEvenAfterFeeding() {
    var completion = new AutoVolleyCompletion();
    for (int i = 0; i < 90; i++) {
      double t = i * .02;
      assertFalse(completion.finished(t, 0, .6, 2, i < 20 || i > 60, false, false));
    }
    assertTrue(completion.finished(2, 0, .6, 2, false, false, false));
  }

  @Test void freshEmptyMustPersistAfterActualFeedAndRespectTheMinimum() {
    var completion = new AutoVolleyCompletion();
    assertFalse(completion.finished(0, 0, .6, 2, false, true, true));
    for (int i = 1; i < 20; i++)
      assertFalse(completion.finished(i * .02, 0, .6, 2, false, true, false));
    for (int i = 20; i < 50; i++)
      assertFalse(completion.finished(i * .02, 0, .6, 2, true, true, false));
    assertTrue(completion.finished(1.02, 0, .6, 2, true, true, false));
    completion.reset();
    assertFalse(completion.finished(0, 0, .6, 2, true, true, true));
    for (int i = 1; i < 30; i++)
      assertFalse(completion.finished(i * .02, 0, .6, 2, true, true, false));
    assertTrue(completion.finished(.60, 0, .6, 2, true, true, false));
  }

  @Test void loadedMinimumCountsActiveFeedingInsteadOfWaitingForReadiness() {
    var completion = new AutoVolleyCompletion();
    assertFalse(completion.finished(0, 0, .6, 3, false, true, true));
    for (int i = 1; i < 100; i++)
      assertFalse(completion.finished(i * .02, 0, .6, 3, false, true, false));
    assertEquals(0, completion.feedingSeconds());
    for (int i = 100; i < 130; i++)
      assertFalse(completion.finished(i * .02, 0, .6, 3, true, true, false),
          "elapsed unready time cannot replace the loaded minimum's active feeding");
    assertTrue(completion.finished(2.62, 0, .6, 3, true, true, false));
    assertEquals(.62, completion.feedingSeconds(), 1e-9);
    completion.reset();
    assertEquals(0, completion.feedingSeconds());
  }

  @Test void fuelReadinessAndRangeInterruptionsRestartEmptyConfirmation() {
    for (int interruption = 0; interruption < 3; interruption++) {
      var completion = new AutoVolleyCompletion();
      assertFalse(completion.finished(0, 0, .6, 2, true, true, true));
      for (int i = 1; i < 15; i++)
        assertFalse(completion.finished(i * .02, 0, .6, 2, true, true, false));
      assertFalse(completion.finished(.30, 0, .6, 2,
          interruption != 0, interruption != 1, interruption == 2));
      for (int i = 16; i < 34; i++)
        assertFalse(completion.finished(i * .02, 0, .6, 2, true, true, false));
      assertTrue(completion.finished(.68, 0, .6, 2, true, true, false));
    }
  }

  @Test void staleClockCannotAccumulateEmptyButCannotExtendTheAbsoluteDeadline() {
    var completion = new AutoVolleyCompletion();
    assertFalse(completion.finished(0, 0, .6, 2, true, true, false));
    assertFalse(completion.finished(.8, 0, .6, 2, true, true, false));
    assertFalse(completion.finished(.82, 0, .6, 2, true, true, false));
    assertFalse(completion.finished(Double.NaN, 0, .6, 2, true, true, false));
    assertFalse(completion.finished(-.02, 0, .6, 2, true, true, false));
    assertTrue(completion.finished(2, 0, .6, 2, false, false, false));
  }
  @Test void lateShortVolleyStillRespectsItsMaximumAndAReusedCommandStartsFresh() {
    var completion = new AutoVolleyCompletion();
    assertFalse(completion.finished(0, 0, .6, .1, false, false, false));
    assertTrue(completion.finished(.10, 0, .6, .1, false, false, false));
    completion.reset();
    for (int i = 0; i < 18; i++)
      assertFalse(completion.finished(1 + i * .02, 1, .1, 2, true, true, false));
    assertTrue(completion.finished(1.36, 1, .1, 2, true, true, false));
  }
}
