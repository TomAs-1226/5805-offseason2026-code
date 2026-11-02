package frc.robot.managers;

/**
 * The ten hopper coordinator states, ported verbatim from team581's {@code
 * frc.robot.robot_manager.hopper_manager.HopperState} (comp-bot, 2026).
 *
 * <p>Each state carries a {@code canBallFill} flag: whether the "ball filling" creep (conveyor +
 * feeder inching fuel up into the tower) is allowed to run while in this state. Only the deployed
 * idle/intaking states allow it — every shooting, ejecting, stowed, or unjamming state forbids it.
 *
 * <p>Renamed from 581's {@code HopperState} to {@code HopperManagerState} to sit cleanly beside
 * {@link RobotManagerState} in this package and to avoid any collision with Catalyst's own {@code
 * frc.lib.catalyst.util.RobotState} utility.
 */
public enum HopperManagerState {
  /** Deployed, intake idle, ball-filling allowed. Initial state. (581 IDLE_DEPLOYED) */
  IDLE_DEPLOYED(true),
  /** Fully stowed: deploy in, all rollers off. No ball-filling. (581 IDLE_STOWED) */
  IDLE_STOWED(false),
  /** Partially stowed to clear the kicker, but still ball-filling. (581 IDLE_SAFE_KICKER_STOW) */
  IDLE_SAFE_KICKER_STOW(false),
  /** Actively intaking fuel. (581 INTAKING) */
  INTAKING(true),
  /** Spitting fuel back out. (581 EJECTING) */
  EJECTING(false),
  /** Clearing a jam by running the intake backward while conveyor + feeder run forward. (581 UNJAMMING) */
  UNJAMMING(false),
  /** Near-speed compaction before shot readiness; the feeder remains stopped. */
  PREPARE_SCORE(false),
  /** Feeding fuel up to shoot into the hub. (581 SCORE) */
  SCORE(false),
  /** Shooting while still intaking more fuel. (581 SCORE_AND_INTAKE) */
  SCORE_AND_INTAKE(false),
  /** Feeding fuel up to lob across the field. (581 FEED) */
  FEED(false),
  /** Feeding (lobbing) while still intaking more fuel. (581 FEED_AND_INTAKE) */
  FEED_AND_INTAKE(false);

  /**
   * Whether the ball-filling creep may run in this state (581 {@code HopperState.canBallFill}).
   * Consumed by {@code HopperManager.whileInState} to decide whether to run the smart ball-fill.
   */
  public final boolean canBallFill;

  HopperManagerState(boolean canBallFill) {
    this.canBallFill = canBallFill;
  }
}
