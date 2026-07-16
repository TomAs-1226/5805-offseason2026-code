package frc.robot.config;

import edu.wpi.first.networktables.BooleanSubscriber;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;

/**
 * A driver-station toggle backed by NetworkTables.
 *
 * <p>Unlike {@link FeatureFlag}, these are live on a real robot — that is the whole point. They sit
 * under the {@code DSOptions} table so a dashboard can flip them between matches.
 *
 * <p>Straight port of 581's implementation. Catalyst has no equivalent: {@code TunableNumber} is
 * double-only and publishes under a hard-coded {@code Catalyst/Tuning} table.
 */
public final class DSOption {
  private static final NetworkTable TABLE = NetworkTableInstance.getDefault().getTable("DSOptions");

  /**
   * Note the {@code entry.set(defaultValue)} — the default is force-written on every boot, so a
   * value left toggled on a dashboard does not silently persist into the next match.
   */
  public static BooleanSubscriber of(String key, boolean defaultValue) {
    var entry = TABLE.getBooleanTopic(key).getEntry(defaultValue);

    entry.set(defaultValue);

    return entry;
  }

  private DSOption() {}
}
