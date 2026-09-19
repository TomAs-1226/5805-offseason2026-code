package frc.robot;

import java.util.function.DoubleSupplier;
import org.wpilib.driverstation.GenericHID;

/**
 * The driver's pad as Catalyst's {@code RumbleEvents} sees it, with every buzz scaled by a live
 * strength - {@code /Catalyst/Numbers/Rumble/Strength}, 0 to 1. Ported from Catalyst X1.
 *
 * <p>{@code RumbleEvents} drives the motors at full strength and has no setting for it, so the scaling
 * happens here, at the one call every pattern goes through. It is a second {@link GenericHID} on the
 * driver's port, used only for rumble: a GenericHID is a port number and its last rumble values,
 * nothing more, and nothing else on Numbers sets a pad's rumble.
 */
final class ScaledRumble extends GenericHID {
  private final DoubleSupplier strength;

  ScaledRumble(int port, DoubleSupplier strength) {
    super(port);
    this.strength = strength;
  }

  @Override
  public void setRumble(RumbleType type, double value) {
    super.setRumble(type, NumbersTunables.rumble(value, strength.getAsDouble()));
  }
}
