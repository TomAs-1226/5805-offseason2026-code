package frc.robot.intake;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

/** Exercise motor-load evidence and interruption semantics with a deterministic clock. */
class IntakeJamRecoveryTest {
  private double sample(IntakeJamRecovery recovery, double now, double rps, double amps) {
    return recovery.voltage(now, true, 8, rps, amps, true);
  }

  private void prime(IntakeJamRecovery recovery) {
    for (int i = 0; i <= 15; i++) assertEquals(8, sample(recovery, i * .02, 70, 12));
  }

  private void jam(IntakeJamRecovery recovery) {
    prime(recovery);
    assertEquals(8, sample(recovery, .32, 0, 70));
    for (int i = 17; i <= 25; i++) assertEquals(8, sample(recovery, i * .02, 0, 70));
    assertEquals(0, sample(recovery, .54, 0, 70));
    assertEquals(IntakeJamRecovery.Phase.STOPPING, recovery.phase());
    assertEquals(1, recovery.attempts());
  }

  @Test
  void aSustainedLoadedStallStopsThenReversesAndSettlesBeforeRetrying() {
    var r = new IntakeJamRecovery();
    jam(r);
    assertEquals(0, sample(r, .60, 0, 70), "must unload before changing direction");
    assertEquals(-4, sample(r, .67, 0, 70));
    assertEquals(IntakeJamRecovery.Phase.REVERSING, r.phase());
    assertEquals(-4, sample(r, .80, -20, 25), "movement does not truncate the bounded clearing pulse");
    assertEquals(0, sample(r, .88, -20, 25));
    assertEquals(IntakeJamRecovery.Phase.SETTLING, r.phase());
    assertEquals(8, sample(r, .98, 0, 70));
    assertEquals(IntakeJamRecovery.Phase.COLLECTING, r.phase());
    assertEquals(1, r.attempts(), "a retry is part of the same held collection session");
    for (int i = 50; i <= 59; i++) assertEquals(8, sample(r, i * .02, 0, 70), "retry has startup grace");
  }

  @Test
  void startupCurrentIsNotMistakenForAJam() {
    var r = new IntakeJamRecovery();
    for (int i = 0; i <= 15; i++) assertEquals(8, sample(r, i * .02, 0, 70));
    assertEquals(0, r.attempts());
    assertEquals(IntakeJamRecovery.Phase.COLLECTING, r.phase());
  }

  @Test
  void briefPinchesAndEachUnloadedOrMovingSampleBreakTheStallDebounce() {
    for (double[] clear : new double[][] {{60, 70}, {0, 12}, {-60, 70}}) {
      var r = new IntakeJamRecovery();
      prime(r);
      for (int i = 16; i <= 22; i++) assertEquals(8, sample(r, i * .02, 0, 70));
      assertEquals(8, sample(r, .46, clear[0], clear[1]));
      for (int i = 24; i <= 31; i++) assertEquals(8, sample(r, i * .02, 0, 70));
      assertEquals(0, r.attempts(), "isolated load spikes cannot accumulate into a jam");
    }
  }

  @Test
  void missingStaleAndNonfiniteSignalsNeverTriggerAutomaticReverse() {
    for (double[] invalid : new double[][] {{Double.NaN, 70}, {0, Double.POSITIVE_INFINITY}, {0, Double.NaN}}) {
      var r = new IntakeJamRecovery();
      for (int i = 0; i < 100; i++) {
        double v = r.voltage(i * .02, true, 8, invalid[0], invalid[1], true);
        assertTrue(v >= 0, "invalid evidence cannot reverse collection");
      }
      assertEquals(0, r.attempts());
    }
    var stale = new IntakeJamRecovery();
    for (int i = 0; i < 100; i++) assertEquals(8, stale.voltage(i * .02, true, 8, 0, 70, false));
    assertEquals(0, stale.attempts());
  }

  @Test
  void signalLossAbortsAnActiveReverseToNeutral() {
    var r = new IntakeJamRecovery();
    jam(r);
    assertEquals(-4, sample(r, .67, 0, 70));
    assertEquals(0, r.voltage(.69, true, 8, 0, 70, false));
    assertEquals(1, r.attempts(), "loss of feedback cannot erase the clearing budget");
    assertEquals(IntakeJamRecovery.Phase.SETTLING, r.phase());
    assertEquals(0, r.voltage(.71, true, 8, 0, 70, false));
    assertEquals(8, sample(r, .82, 70, 12), "forward retry resumes only with fresh feedback after neutral settling");
  }

  @Test
  void reverseDeadlineGuardAlsoWorksWithoutAnyNewCollectionRequest() {
    var r = new IntakeJamRecovery();
    jam(r);
    assertFalse(r.reverseExpired(.60), "stopping is already neutral");
    sample(r, .67, 0, 70);
    assertFalse(r.reverseExpired(.80));
    assertTrue(r.reverseExpired(.88));
    assertTrue(r.reverseExpired(Double.NaN));
    assertTrue(r.reverseExpired(.10));
    assertEquals(1, r.attempts(), "checking the watchdog must not erase the retry budget");
    assertEquals(0, sample(r, .88, 0, 70));
    assertEquals(1, r.attempts());
  }

  @Test
  void disableReleaseAndClockDiscontinuitiesCannotResumeARetainedReverse() {
    var disabled = new IntakeJamRecovery();
    jam(disabled);
    assertEquals(-4, sample(disabled, .67, 0, 70));
    assertEquals(0, disabled.voltage(.69, false, 8, 0, 70, true));
    assertEquals(8, sample(disabled, .71, 0, 70));
    assertEquals(0, disabled.attempts());
    var released = new IntakeJamRecovery();
    jam(released);
    released.reset();
    assertEquals(8, sample(released, .56, 0, 70));
    assertEquals(0, released.attempts());
    var gap = new IntakeJamRecovery();
    jam(gap);
    assertEquals(-4, sample(gap, .67, 0, 70));
    assertEquals(0, sample(gap, 1.0, 0, 70), "a late reverse request must settle before applying forward voltage");
    assertEquals(1, gap.attempts());
    assertEquals(8, sample(gap, 1.1, 70, 12));
    assertEquals(0, sample(gap, .10, 0, 70));
    assertEquals(1, gap.attempts());
    assertEquals(0, sample(gap, Double.NaN, 0, 70));
    assertEquals(0, sample(gap, 1.2, 0, 70));
    assertEquals(8, sample(gap, 1.3, 70, 12));
    assertEquals(1, gap.attempts());
  }

  @Test
  void repeatedFeedbackGlitchesCannotBuyAdditionalReverseAttempts() {
    var r = new IntakeJamRecovery();
    int reverseEntries = 0;
    boolean interruptNext = false;
    var previous = IntakeJamRecovery.Phase.COLLECTING;
    for (int i = 0; i <= 500; i++) {
      r.voltage(i * .02, true, 8, 0, 70, !interruptNext);
      interruptNext = r.phase() == IntakeJamRecovery.Phase.REVERSING && previous != r.phase();
      if (interruptNext) reverseEntries++;
      previous = r.phase();
    }
    assertEquals(3, reverseEntries);
    assertEquals(3, r.attempts());
    assertEquals(IntakeJamRecovery.Phase.LOCKED, r.phase());
    assertEquals(0, r.voltage(12, true, 8, 0, 70, false), "a locked roller remains stopped across signal gaps");
    assertEquals(3, r.attempts());
    assertEquals(0, sample(r, 13, 70, 12));
    assertEquals(IntakeJamRecovery.Phase.LOCKED, r.phase());
  }

  @Test
  void aPersistentJamGetsOnlyThreeClearingAttemptsUntilTheRequestIsReleased() {
    var r = new IntakeJamRecovery();
    int reverseEntries = 0;
    var previous = IntakeJamRecovery.Phase.COLLECTING;
    for (int i = 0; i <= 300; i++) {
      double volts = sample(r, i * .02, 0, 70);
      if (r.phase() == IntakeJamRecovery.Phase.REVERSING && previous != r.phase()) reverseEntries++;
      assertTrue(volts == 0 || volts == -4 || volts == 8);
      previous = r.phase();
    }
    assertEquals(3, reverseEntries, "a persistent blockage must not hammer the remaining pulley indefinitely");
    assertEquals(3, r.attempts());
    assertEquals(IntakeJamRecovery.Phase.LOCKED, r.phase());
    assertEquals(0, sample(r, 6.02, 70, 12), "successful motion alone must not secretly rearm an exhausted session");
    r.reset();
    assertEquals(8, sample(r, 6.04, 0, 70));
    assertEquals(0, r.attempts());
  }
}
