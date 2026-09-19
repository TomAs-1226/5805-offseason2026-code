package frc.robot.hub;

import java.util.Optional;
import org.wpilib.driverstation.RobotState;

/**
 * The 2026 hub shift schedule, as pure functions.
 *
 * <p>Straight port of 581's {@code com.team581.util.FmsUtil}
 * ({@code frc-2026/shared/src/main/java/com/team581/util/FmsUtil.java}), with one deliberate change:
 * every function here is a <em>pure function of {@code (matchTimeSeconds, wonAuto)}</em>. 581's
 * original read the FMS game-specific message and the {@code DriverStation} clock/alliance from
 * inside these methods, which made them impossible to unit-test. All of that impurity moves up into
 * {@link HubActivity}; the shift ladders themselves are ported verbatim. That is the whole point of
 * splitting this out — the ladders are the bug-prone part and this is where they get tested.
 *
 * <p>All timestamps are seconds since MATCH START (auto start), not since teleop.
 */
public final class FmsUtil {
  // Match-period shift thresholds in seconds. Verbatim from 581 FmsUtil.
  private static final double SHIFT1_TIMESTAMP = 33.0;
  private static final double SHIFT2_TIMESTAMP = 58.0;
  private static final double SHIFT3_TIMESTAMP = 83.0;
  private static final double SHIFT4_TIMESTAMP = 108.0;
  private static final double ENDGAME_TIMESTAMP = 133.0;

  /** Total match length in seconds. Also the beast-mode reference point. Public, per 581. */
  public static final double ENDGAME_DURATION = 163.0;

  // Shift-label / next-change ladder bounds. Verbatim from 581 FmsUtil. Note these use {@code <=}
  // while the active ladder above uses {@code >=}: the boundary second belongs to the *earlier*
  // segment for labels and the *later* segment for activity. That asymmetry is 581's; do not
  // reconcile the two ladders.
  private static final double SHIFT4_TIME_DURATION = 133.0;
  private static final double SHIFT3_TIME_DURATION = 108.0;
  private static final double SHIFT2_TIME_DURATION = 83.0;
  private static final double SHIFT1_TIME_DURATION = 58.0;
  private static final double TRANSITION_DURATION = 33.0;

  private static final double AUTO_DURATION = 20.0;

  /** Teleop-timer re-base offset: teleop starts 23 s into the match clock. Public, per 581. */
  public static final double MATCH_TIME_AT_TELEOP_START = 23.0;

  /** Match clock reads 0 at auto start. Public, per 581. */
  public static final double MATCH_TIME_AT_AUTO_START = 0;

  private FmsUtil() {}

  /**
   * Whether the hub is scoring-active at {@code matchTimeSeconds}, given who won auto.
   *
   * <p>Verbatim port of 581 {@code FmsUtil.isHubActive}. Evaluated top-down; the boundary second
   * belongs to the later segment ({@code >=}). Pattern from 33 s: NOT-winner, winner, NOT-winner,
   * winner, then everyone once endgame opens at 133 s. The auto winner is <em>inactive</em> during
   * shift 1 (33-58 s) and shift 3 (83-108 s).
   *
   * @param matchTimeSeconds seconds since match (auto) start
   * @param wonAuto true if this alliance is the resolved auto winner
   * @return true if the hub accepts scoring right now
   */
  public static boolean isHubActive(double matchTimeSeconds, boolean wonAuto) {
    if (matchTimeSeconds >= ENDGAME_TIMESTAMP) {
      return true;
    }
    if (matchTimeSeconds >= SHIFT4_TIMESTAMP) {
      return wonAuto;
    }
    if (matchTimeSeconds >= SHIFT3_TIMESTAMP) {
      return !wonAuto;
    }
    if (matchTimeSeconds >= SHIFT2_TIMESTAMP) {
      return wonAuto;
    }
    if (matchTimeSeconds >= SHIFT1_TIMESTAMP) {
      return !wonAuto;
    }
    return true;
  }

  /**
   * The time-of-flight lookahead gate: will the hub be active when a ball fired now actually
   * arrives?
   *
   * <p>Verbatim port of 581 {@code HubActivity.calculateTOFBasedHubActive}, lifted here so it is
   * pure and testable. Two probes straddle the arrival time by {@code ±hubDelaySeconds} and the
   * result is their <strong>OR</strong>.
   *
   * <p>581 defect-adjacent, kept deliberately: the OR is intentionally PERMISSIVE, not conservative.
   * Near a shift boundary the two probes disagree, and OR means "if <em>either</em> edge of the
   * uncertainty window is active, take the shot" — which WIDENS the firing window by ~{@code
   * hubDelaySeconds} on each side of every boundary. Do NOT "correct" this to AND during
   * maintenance; it is a deliberate bet that the field's shift edge is fuzzy/laggy.
   *
   * @param matchTimeSeconds seconds since match (auto) start
   * @param tofSeconds the shot's time of flight (how far ahead to look)
   * @param hubDelaySeconds half-width of the ± uncertainty window around arrival
   * @param wonAuto true if this alliance is the resolved auto winner
   * @return true if either straddling probe reports the hub active
   */
  public static boolean isHubActiveWithTof(
      double matchTimeSeconds, double tofSeconds, double hubDelaySeconds, boolean wonAuto) {
    boolean risingTofOffsetHubActive =
        isHubActive(matchTimeSeconds + tofSeconds + hubDelaySeconds, wonAuto);
    boolean fallingTofOffsetHubActive =
        isHubActive(matchTimeSeconds + tofSeconds - hubDelaySeconds, wonAuto);
    return risingTofOffsetHubActive || fallingTofOffsetHubActive;
  }

  /**
   * The dashboard label for the current shift.
   *
   * <p>Verbatim port of 581 {@code FmsUtil.currentShift}, minus the {@code
   * RobotState.isDisabled()/isTeleop()} guard at the top — that guard is impure and now lives in
   * {@link HubActivity}. The transition segment ({@code <= 33 s}) still distinguishes the three FMS
   * outcomes, so it takes the raw {@link Optional}: empty (no FMS / simulation) reads "TRANSITION",
   * present reads "WON"/"LOST".
   *
   * @param matchTimeSeconds seconds since match (auto) start
   * @param maybeWonAuto the resolved auto-winner tri-state; empty when there is no FMS answer
   * @return the shift label, or "" past the end of the match
   */
  public static String currentShift(double matchTimeSeconds, Optional<Boolean> maybeWonAuto) {
    if (matchTimeSeconds <= TRANSITION_DURATION) {
      if (maybeWonAuto.isEmpty()) {
        return "TRANSITION";
      }
      if (maybeWonAuto.orElseThrow()) {
        return "WON";
      }
      return "LOST";
    }
    if (matchTimeSeconds <= SHIFT1_TIME_DURATION) {
      return "SHIFT 1";
    }
    if (matchTimeSeconds <= SHIFT2_TIME_DURATION) {
      return "SHIFT 2";
    }
    if (matchTimeSeconds <= SHIFT3_TIME_DURATION) {
      return "SHIFT 3";
    }
    if (matchTimeSeconds <= SHIFT4_TIME_DURATION) {
      return "SHIFT 4";
    }
    if (matchTimeSeconds <= ENDGAME_DURATION) {
      return "ENDGAME";
    }
    return "";
  }

  /**
   * Seconds until the next hub state change, for the driver countdown.
   *
   * <p>Verbatim port of 581 {@code FmsUtil.timeUntilNextShift} (renamed here to match the port's
   * naming), with the internal {@code isAutoWinner().orElse(default)} resolution hoisted into the
   * {@code wonAuto} parameter.
   *
   * <p>581 defect-adjacent, kept deliberately: the {@code <= 133 s} branch depends on {@code
   * wonAuto}. If you WON auto you are active through shift 4 AND endgame <em>contiguously</em>, so
   * the next actual <em>change</em> is match end (163 s), not 133 s. A loser's next change is 133 s.
   * This wonAuto-dependent branch is easy to "simplify" into a bug — leave it.
   *
   * @param matchTimeSeconds seconds since match (auto) start
   * @param wonAuto true if this alliance is the resolved auto winner
   * @return seconds until the next change, clamped to 0 past the end of the match
   */
  public static double timeUntilNextShiftChange(double matchTimeSeconds, boolean wonAuto) {
    if (matchTimeSeconds <= AUTO_DURATION) {
      return AUTO_DURATION - matchTimeSeconds;
    }
    if (matchTimeSeconds <= MATCH_TIME_AT_TELEOP_START) {
      return MATCH_TIME_AT_TELEOP_START - matchTimeSeconds;
    }
    if (matchTimeSeconds <= TRANSITION_DURATION) {
      return TRANSITION_DURATION - matchTimeSeconds;
    }
    if (matchTimeSeconds <= SHIFT1_TIME_DURATION) {
      return SHIFT1_TIME_DURATION - matchTimeSeconds;
    }
    if (matchTimeSeconds <= SHIFT2_TIME_DURATION) {
      return SHIFT2_TIME_DURATION - matchTimeSeconds;
    }
    if (matchTimeSeconds <= SHIFT3_TIME_DURATION) {
      return SHIFT3_TIME_DURATION - matchTimeSeconds;
    }
    if (matchTimeSeconds <= SHIFT4_TIME_DURATION) {
      // 581 defect, kept deliberately: winner's shift 4 and endgame are contiguous, so the next
      // change is match end, not 133 s.
      if (wonAuto) {
        return ENDGAME_DURATION - matchTimeSeconds;
      }
      return SHIFT4_TIME_DURATION - matchTimeSeconds;
    }
    if (matchTimeSeconds <= ENDGAME_DURATION) {
      return ENDGAME_DURATION - matchTimeSeconds;
    }
    return 0.0;
  }
}
