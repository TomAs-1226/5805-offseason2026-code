package frc.robot.managers;

/**
 * The thirteen top-level robot coordinator states, ported verbatim from team581's {@code
 * frc.robot.robot_manager.RobotState} (comp-bot, 2026).
 *
 * <p>Renamed from 581's {@code RobotState} to {@code RobotManagerState} because Catalyst already
 * ships a {@code frc.lib.catalyst.util.RobotState} (a match-time utility) — the two would collide on
 * import. The state set and the {@link #isFeeding()} / {@link #isScoring()} helpers are otherwise
 * unchanged.
 *
 * <p>Four parallel pipelines, each a two-step {@code PREPARE_X -> X} handshake: SCORE (into the
 * hub), FEED (lob across the field), their FALLBACK variants (aim from a preset point when
 * localization is unhealthy), and FORCE_SCORE (pit/tuning, bypasses interlocks). WARMUP_SCORE /
 * WARMUP_FEED pre-spin the shooter with the hood down for latency hiding.
 *
 * <p>There are deliberately <b>no climb states here</b>: 581's comp-bot climb lives in a separate
 * mechanism, not in the robot-manager state machine, so there is nothing to stub.
 */
public enum RobotManagerState {
  /** Everything idle/stowed. Initial state. */
  IDLE,

  // Tuning / pit only — bypasses every field/pose interlock.
  PREPARE_FORCE_SCORE,
  FORCE_SCORE,

  // Score-into-hub pipeline.
  WARMUP_SCORE,
  PREPARE_SCORE,
  SCORE,

  // Feed-across-field pipeline.
  WARMUP_FEED,
  PREPARE_FEED,
  FEED,

  // Fallback score pipeline (localization unhealthy — aim from a preset point).
  PREPARE_FALLBACK_SCORE,
  FALLBACK_SCORE,

  // Fallback feed pipeline (localization unhealthy — feed at a preset distance).
  PREPARE_FALLBACK_FEED,
  FALLBACK_FEED,

  /** Manual jam clear; no auto-exit. */
  UNJAM;

  /** True for the four feeding states (581 {@code RobotState.isFeeding()}). */
  public boolean isFeeding() {
    return switch (this) {
      case PREPARE_FALLBACK_FEED, FALLBACK_FEED, PREPARE_FEED, FEED -> true;
      default -> false;
    };
  }

  /** True for the four scoring states (581 {@code RobotState.isScoring()}). */
  public boolean isScoring() {
    return switch (this) {
      case PREPARE_FALLBACK_SCORE, FALLBACK_SCORE, PREPARE_SCORE, SCORE -> true;
      default -> false;
    };
  }
}
