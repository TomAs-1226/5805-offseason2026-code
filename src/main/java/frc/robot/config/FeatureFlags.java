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

  private FeatureFlags() {}
}
