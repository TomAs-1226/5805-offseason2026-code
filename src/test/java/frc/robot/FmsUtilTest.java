package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.hub.FmsUtil;
import java.util.Optional;
import java.util.stream.Stream;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.Arguments;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.MethodSource;

/**
 * Exhaustive tests of the 2026 hub shift ladders.
 *
 * <p>{@link FmsUtil} is pure, so this needs no HAL, no NetworkTables, and no simulated driver
 * station — every case is a plain {@code (time, wonAuto) -> value} check. The two spots the spec
 * flags as easy to "correct" into bugs get dedicated, explicitly-named tests at the bottom: the
 * PERMISSIVE OR in the TOF probe, and the wonAuto-dependent {@code t <= 133 s} branch of the
 * countdown.
 */
class FmsUtilTest {
  private static final double EPS = 1e-9;

  // --- isHubActive: the >= ladder, both wonAuto branches, boundaries included ------------------

  @ParameterizedTest(name = "isHubActive(t={0}, wonAuto={1}) == {2}")
  @CsvSource({
    // Auto + transition window: always active for everyone, either branch.
    "0.0,    true,  true",
    "0.0,    false, true",
    "32.999, true,  true",
    "32.999, false, true",
    // Shift 1 [33,58): NOT-winner active. Boundary 33.0 belongs to the later segment (>=).
    "33.0,   true,  false",
    "33.0,   false, true",
    "45.0,   true,  false",
    "45.0,   false, true",
    "57.999, true,  false",
    "57.999, false, true",
    // Shift 2 [58,83): winner active.
    "58.0,   true,  true",
    "58.0,   false, false",
    "82.999, true,  true",
    "82.999, false, false",
    // Shift 3 [83,108): NOT-winner active.
    "83.0,   true,  false",
    "83.0,   false, true",
    "107.999, true, false",
    "107.999, false, true",
    // Shift 4 [108,133): winner active.
    "108.0,  true,  true",
    "108.0,  false, false",
    "132.999, true, true",
    "132.999, false, false",
    // Endgame [133,inf): always active for everyone.
    "133.0,  true,  true",
    "133.0,  false, true",
    "200.0,  true,  true",
    "200.0,  false, true",
  })
  void isHubActiveMatchesLadder(double t, boolean wonAuto, boolean expected) {
    assertEquals(expected, FmsUtil.isHubActive(t, wonAuto));
  }

  // --- timeUntilNextShiftChange: the <= ladder, including the wonAuto-dependent t<=133 branch ---

  @ParameterizedTest(name = "timeUntilNextShiftChange(t={0}, wonAuto={1}) == {2}")
  @CsvSource({
    // Auto (<=20) counts to 20.
    "0.0,   true,  20.0",
    "20.0,  true,  0.0",
    // Auto->teleop gap (<=23) counts to 23.
    "21.0,  true,  2.0",
    "23.0,  true,  0.0",
    // Transition (<=33) counts to 33.
    "25.0,  true,  8.0",
    "33.0,  true,  0.0",
    // Shift 1 (<=58).
    "40.0,  true,  18.0",
    "58.0,  true,  0.0",
    // Shift 2 (<=83).
    "70.0,  true,  13.0",
    "83.0,  true,  0.0",
    // Shift 3 (<=108).
    "90.0,  true,  18.0",
    "108.0, true,  0.0",
    // Shift 4 (<=133): BOTH branches. Winner is contiguous into endgame -> counts to 163;
    // loser counts to 133.
    "120.0, true,  43.0",
    "120.0, false, 13.0",
    "133.0, true,  30.0",
    "133.0, false, 0.0",
    // Endgame (<=163) counts to match end.
    "150.0, true,  13.0",
    "163.0, true,  0.0",
    // Past the match: clamped to 0.
    "170.0, true,  0.0",
    "170.0, false, 0.0",
  })
  void timeUntilNextShiftChangeMatchesLadder(double t, boolean wonAuto, double expected) {
    assertEquals(expected, FmsUtil.timeUntilNextShiftChange(t, wonAuto), EPS);
  }

  // --- currentShift: labels + the tri-state transition window -----------------------------------

  static Stream<Arguments> currentShiftCases() {
    return Stream.of(
        // Transition window (<=33) reads the raw FMS tri-state.
        Arguments.of(10.0, Optional.empty(), "TRANSITION"),
        Arguments.of(10.0, Optional.of(true), "WON"),
        Arguments.of(10.0, Optional.of(false), "LOST"),
        Arguments.of(33.0, Optional.empty(), "TRANSITION"),
        Arguments.of(33.0, Optional.of(true), "WON"),
        Arguments.of(33.0, Optional.of(false), "LOST"),
        // Past transition the label is winner-independent (<= ladder).
        Arguments.of(40.0, Optional.of(true), "SHIFT 1"),
        Arguments.of(58.0, Optional.empty(), "SHIFT 1"),
        Arguments.of(70.0, Optional.of(false), "SHIFT 2"),
        Arguments.of(83.0, Optional.empty(), "SHIFT 2"),
        Arguments.of(90.0, Optional.of(true), "SHIFT 3"),
        Arguments.of(108.0, Optional.empty(), "SHIFT 3"),
        Arguments.of(120.0, Optional.of(true), "SHIFT 4"),
        Arguments.of(133.0, Optional.empty(), "SHIFT 4"),
        Arguments.of(150.0, Optional.of(true), "ENDGAME"),
        Arguments.of(163.0, Optional.empty(), "ENDGAME"),
        // Past the match.
        Arguments.of(170.0, Optional.of(true), ""),
        Arguments.of(170.0, Optional.empty(), ""));
  }

  @ParameterizedTest(name = "currentShift(t={0}, {1}) == \"{2}\"")
  @MethodSource("currentShiftCases")
  void currentShiftMatchesLadder(double t, Optional<Boolean> maybeWonAuto, String expected) {
    assertEquals(expected, FmsUtil.currentShift(t, maybeWonAuto));
  }

  // --- isHubActiveWithTof: the permissive OR probe, at and away from boundaries ------------------

  @ParameterizedTest(name = "isHubActiveWithTof(t={0}, tof={1}, off={2}, wonAuto={3}) == {4}")
  @CsvSource({
    // Deep inside an active window: obviously active.
    "10.0, 0.0, 2.0, true,  true",
    // Deep inside an inactive window (winner in shift 1): both probes inactive -> inactive.
    "45.0, 0.0, 2.0, true,  false",
    // Deep inside an inactive window (non-winner in shift 2): both probes inactive -> inactive.
    "70.0, 0.0, 2.0, false, false",
    // Straddling the 33 s boundary (winner): arrival is inactive but the falling probe reaches back
    // into the always-active auto window -> OR keeps it active. This is the widening.
    "33.0, 0.0, 2.0, true,  true",
    // Straddling the 58 s boundary (winner): rising probe reaches into active shift 2 -> active.
    "57.0, 0.0, 2.0, true,  true",
    // A live TOF pushes the lookahead fully into a dead window: 30 s + 5 s flight lands at 35 s
    // (inactive for the winner) and even the falling probe at 33 s is inactive -> don't shoot.
    "30.0, 5.0, 2.0, true,  false",
    // Endgame is active for everyone regardless of branch.
    "133.0, 0.0, 2.0, true,  true",
    "133.0, 0.0, 2.0, false, true",
  })
  void isHubActiveWithTofMatchesProbe(
      double t, double tof, double offset, boolean wonAuto, boolean expected) {
    assertEquals(expected, FmsUtil.isHubActiveWithTof(t, tof, offset, wonAuto));
  }

  // --- The two spots the spec flags as easy to "correct" into bugs ------------------------------

  /**
   * The TOF probe ORs its two straddling samples on purpose. At a boundary the samples disagree, and
   * OR (not AND) is what widens the firing window. This test pins that behavior so a future "fix" to
   * AND fails loudly.
   */
  @Test
  void tofProbeIsPermissiveOrNotConservativeAnd() {
    double t = 33.0;
    double tof = 0.0;
    double offset = 2.0;
    boolean wonAuto = true;

    // The two straddling probes genuinely disagree at this boundary...
    boolean rising = FmsUtil.isHubActive(t + tof + offset, wonAuto); // 35 s -> shift 1 -> inactive
    boolean falling = FmsUtil.isHubActive(t + tof - offset, wonAuto); // 31 s -> auto -> active
    assertFalse(rising, "rising probe should be inactive just after the 33 s boundary");
    assertTrue(falling, "falling probe should reach back into the active auto window");

    // ...and OR takes the shot; AND would have refused it.
    assertTrue(
        FmsUtil.isHubActiveWithTof(t, tof, offset, wonAuto),
        "OR probe must permit the shot when either edge is active (deliberate widening)");
    assertFalse(
        rising && falling, "AND of the probes would refuse here — that is the bug to avoid");
  }

  /**
   * At {@code t <= 133 s} the countdown depends on who won auto: the winner's shift 4 runs
   * contiguously into endgame, so the next actual change is match end (163 s), while the loser's
   * next change is the 133 s endgame boundary.
   */
  @Test
  void countdownShift4BranchDependsOnAutoWinner() {
    double t = 120.0;
    assertEquals(
        163.0 - t,
        FmsUtil.timeUntilNextShiftChange(t, true),
        EPS,
        "winner counts through shift 4 straight to match end");
    assertEquals(
        133.0 - t,
        FmsUtil.timeUntilNextShiftChange(t, false),
        EPS,
        "loser counts to the 133 s endgame boundary");
  }
}
