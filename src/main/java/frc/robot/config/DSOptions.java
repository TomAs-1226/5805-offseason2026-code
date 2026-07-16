package frc.robot.config;

import edu.wpi.first.networktables.BooleanSubscriber;

/**
 * Driver-station toggles, ported from 581.
 *
 * <p>All of these are live NetworkTables booleans, so they exist even though most of their readers
 * (vision, the hopper, autos, hub activity) have not been ported yet. They are declared now so the
 * table shape is stable from the start.
 */
public final class DSOptions {
  public static final BooleanSubscriber USE_TAG_LIMELIGHTS = DSOption.of("UseTagLimelights", true);
  public static final BooleanSubscriber USE_HUB_STATE = DSOption.of("UseHubState", true);
  public static final BooleanSubscriber USE_BUMP_ASSIST = DSOption.of("UseBumpAssist", false);
  public static final BooleanSubscriber USE_CANRANGE = DSOption.of("UseCANRange", true);
  public static final BooleanSubscriber USE_TOWER_SENSOR =
      DSOption.of("UseTowerSensor", RobotKind.IS_COMP_BOT);

  /**
   * Drives hub behavior when there is no FMS game-specific message — i.e. it is the only thing
   * driving hub activity in simulation. Not optional polish.
   */
  public static final BooleanSubscriber DEFAULT_WON_AUTO = DSOption.of("DefaultWonAuto", true);

  public static final BooleanSubscriber RESET_POSE_FOR_AUTO = DSOption.of("ResetPoseForAuto", true);
  public static final BooleanSubscriber USE_TELEOP_TIMER = DSOption.of("UseTeleopTimer", true);

  /** Load-bearing for bench testing — gates pit-only behavior. */
  public static final BooleanSubscriber PIT_FUNCTIONALITY = DSOption.of("PitFunctionality", false);

  private DSOptions() {}
}
