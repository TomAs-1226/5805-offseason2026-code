package frc.robot.power;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.hardware.TalonFX;
import frc.lib.catalyst.hardware.CatalystMotor;

/**
 * The channels that set real motors' supply limits, for {@link PowerManager}. They block while each motor
 * acknowledges; the manager's writer thread runs them.
 *
 * <p>A plain Talon's current limits are read once, the first time, and kept: the stator limit is left as the motor
 * had it, and every later change is one write rather than a read and a write. (A full first write takes about a
 * second in simulation for Numbers' 21 motors.) Nothing else changes these limits at runtime; if something ever did,
 * this would put its stator limit back.
 */
public final class SupplyLimits {

    private SupplyLimits() {}

    /**
     * A Catalyst motor and every follower it drives. Catalyst's {@code setSupplyCurrentLimit} writes the leader alone
     * (FrcCatalyst 2.0.0-alpha.3) though its builder gave the followers the same limits at boot, so a follower would
     * keep its boot limit through every state; the followers are written here as well.
     */
    public static PowerManager.Channel of(CatalystMotor motor) {
        PowerManager.Channel followers = of(motor.getFollowerTalonFXs().toArray(TalonFX[]::new));
        return amps -> {
            motor.setSupplyCurrentLimit(amps);
            followers.applySupplyLimit(amps);
        };
    }

    /** Plain TalonFXs: the deploy's pair, the drive motors. */
    public static PowerManager.Channel of(TalonFX... motors) {
        TalonFX[] each = motors.clone();
        CurrentLimitsConfigs[] known = new CurrentLimitsConfigs[each.length];
        return amps -> {
            for (int i = 0; i < each.length; i++) {
                if (known[i] == null) {
                    known[i] = read(each[i]);
                }
                write(each[i], known[i], amps);
            }
        };
    }

    private static CurrentLimitsConfigs read(TalonFX motor) {
        CurrentLimitsConfigs limits = new CurrentLimitsConfigs();
        StatusCode read = motor.getConfigurator().refresh(limits);
        if (!read.isOK()) {
            // Writing blind would put back whatever stator limit a fresh config holds.
            throw new IllegalStateException("id " + motor.getDeviceID() + ": current limits not read (" + read + ")");
        }
        return limits;
    }

    private static void write(TalonFX motor, CurrentLimitsConfigs limits, double amps) {
        limits.SupplyCurrentLimitEnable = true;
        limits.SupplyCurrentLimit = amps;
        StatusCode wrote = motor.getConfigurator().apply(limits);
        if (!wrote.isOK()) {
            throw new IllegalStateException("id " + motor.getDeviceID() + ": supply limit not written (" + wrote + ")");
        }
    }
}
