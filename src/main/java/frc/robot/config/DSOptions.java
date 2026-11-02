package frc.robot.config;

import org.wpilib.networktables.BooleanSubscriber;

/**
 * Driver-station toggles, ported from 581.
 *
 * <p>All of these are live NetworkTables booleans, so they exist even though most of their readers
 * (vision, the hopper, autos, hub activity) have not been ported yet. They are declared now so the
 * table shape is stable from the start.
 */
public final class DSOptions {
  /** Off: no tag fix is fused, localization reads LOST and normal shooting waits for usable pose. */
  public static final BooleanSubscriber USE_TAG_LIMELIGHTS = DSOption.of("UseTagLimelights", true);

  /**
   * Hub-tag priority (HubTagMode): on by default since CAMIS, where mixing cameras on different tags
   * made the pose jump 30 cm. Turn off in the pit to return every camera to all field tags.
   */
  public static final BooleanSubscriber USE_HUB_TAG_MODE = DSOption.of("UseHubTagMode", true);
  public static final BooleanSubscriber USE_HUB_STATE = DSOption.of("UseHubState", true);
  /**
   * 581's bump assist (FieldAssist): driving at a bump, the heading snaps square to it and the driver
   * keeps the speed. It acts only at assist level FULL; this switch takes it out of FULL.
   */
  public static final BooleanSubscriber USE_BUMP_ASSIST = DSOption.of("UseBumpAssist", true);

  /**
   * The trench assist (FieldAssist): driving at a trench, the robot is steered onto its centre line. It
   * acts only at assist level FULL; this switch takes it out of FULL.
   */
  public static final BooleanSubscriber USE_TRENCH_ASSIST = DSOption.of("UseTrenchAssist", true);

  /**
   * Shadow mode: the shared control computes and logs its decision (Numbers/Shared/...) while the
   * sticks alone drive the robot. For the first minutes of a new assist on the real robot.
   */
  public static final BooleanSubscriber ASSIST_SHADOW = DSOption.of("AssistShadow", false);
  public static final BooleanSubscriber USE_CANRANGE = DSOption.of("UseCANRange", true);
  /** Legacy dashboard key only. Numbers uses USE_CANRANGE; no SmartIO tower sensor is constructed. */
  @Deprecated
  public static final BooleanSubscriber USE_TOWER_SENSOR = DSOption.of("UseTowerSensor", false);

  /**
   * Who won auto, in SIMULATION only, where there is no FMS. On the robot an absent FMS message
   * falls to the operator's won/lost buttons and then to "unknown" (hub gate open), never to this -
   * see HubActivity.resolveWinner.
   */
  public static final BooleanSubscriber DEFAULT_WON_AUTO = DSOption.of("DefaultWonAuto", true);

  public static final BooleanSubscriber RESET_POSE_FOR_AUTO = DSOption.of("ResetPoseForAuto", true);
  public static final BooleanSubscriber USE_TELEOP_TIMER = DSOption.of("UseTeleopTimer", true);

  /** Load-bearing for bench testing — gates pit-only behavior. */
  public static final BooleanSubscriber PIT_FUNCTIONALITY = DSOption.of("PitFunctionality", false);

  private DSOptions() {}
}
