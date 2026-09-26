package frc.robot.config;

import java.util.function.BooleanSupplier;

/**
 * Behavior toggles, ported from 581. Live in simulation, constant on a real robot — see {@link
 * FeatureFlag}.
 *
 * <p>581's {@code CLAMPED_AUTO_POINTS} is omitted: it is defined on their {@code autos.Point}
 * class, which lands with the Trailblazer port.
 */
public final class FeatureFlags {
  public static final BooleanSupplier INTEGRATION_TEST = FeatureFlag.of("IntegrationTest", false);

  public static final BooleanSupplier BRING_UP = FeatureFlag.of("BringUp", false);

  public static final BooleanSupplier REGRESSION_MODEL = FeatureFlag.of("RegressionModel", false);

  public static final BooleanSupplier TOF_REGRESSION_MODEL =
      FeatureFlag.of("TofRegressionModel", false);

  public static final BooleanSupplier CANCEL_IN_PROGRESS_SHOT =
      FeatureFlag.of("CancelInProgressShot", true);

  public static final BooleanSupplier CLUSTER_MAP = FeatureFlag.of("ClusterMap", true);

  public static final BooleanSupplier SMART_WARMUP = FeatureFlag.of("SmartWarmup", true);

  public static final BooleanSupplier UNBEACH_AUTO_IRL = FeatureFlag.of("UnbeachAutoIRL", true);
  public static final BooleanSupplier UNBEACH_AUTO_SIM_ONLY =
      FeatureFlag.of("UnbeachAutoSimOnly", false);

  /**
   * Home the deploy <b>inward</b> in autonomous, as 581's code evidently meant to.
   *
   * <p>581's {@code Deploy.home()} asks for an inward home in autonomous and then unconditionally
   * asks for an outward one on the next line, with no {@code else} between them. Since a homing
   * request is a plain field assignment, the second always wins: the deploy homes to full extension
   * in every match phase, and the inward branch has never once run. That was ported verbatim and left
   * alone on purpose, so it is still true here.
   *
   * <p>This flag turns the intent on. It is a flag and not just a fix because it changes where a
   * mechanism physically drives at the start of a match, and that wants a bench check before it wants
   * a robot: a deploy that extends fully at auto start may not fit the starting configuration.
   * <b>Verify on the bench, then decide.</b> Default true because extending at auto start is the
   * behaviour more likely to be wrong, and because a flag that defaults to the bug is a flag nobody
   * turns on.
   */
  public static final BooleanSupplier HOME_DEPLOY_INWARD_IN_AUTO =
      FeatureFlag.of("HomeDeployInwardInAuto", true);

  private FeatureFlags() {}
}
