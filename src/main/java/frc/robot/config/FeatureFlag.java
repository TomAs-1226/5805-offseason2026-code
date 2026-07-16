package frc.robot.config;

import edu.wpi.first.networktables.NetworkTableInstance;
import java.util.function.BooleanSupplier;

/**
 * A compile-time-ish toggle for robot behavior.
 *
 * <p>Semantics are ported verbatim from 581 and are deliberately asymmetric: in simulation a flag
 * is a live NetworkTables entry you can flip, and on a real robot it is a constant folded to its
 * default. 581 tunes in the simulator, hard-codes the winner, and redeploys.
 *
 * <p>581 backed the simulation case with {@code DogLog.tunable}; this uses NetworkTables directly
 * since the port does not carry DogLog. The observable behavior is the same.
 *
 * <p>If you want a toggle that is live at an event, you want {@link DSOption}, not this.
 */
public final class FeatureFlag {
  public static BooleanSupplier of(String name, boolean defaultValue) {
    if (GlobalConfig.IS_DEVELOPMENT) {
      var entry =
          NetworkTableInstance.getDefault()
              .getTable("FeatureFlags")
              .getBooleanTopic(name)
              .getEntry(defaultValue);
      entry.set(defaultValue);
      return entry::get;
    }

    return () -> defaultValue;
  }

  private FeatureFlag() {}
}
