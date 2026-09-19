package frc.robot.power;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.hardware.TalonFX;
import frc.lib.catalyst.hardware.CatalystMotor;

/** The channels that set real motors' supply limits, for {@link PowerManager}. They block; the manager's writer runs them. */
public final class SupplyLimits {

    private SupplyLimits() {}

    /**
     * A Catalyst motor and every follower it drives. Catalyst's {@code setSupplyCurrentLimit} writes the leader alone
     * (FrcCatalyst 2.0.0-alpha.3) though its builder gave the followers the same limits at boot, so a follower would
     * keep its boot limit through every state; the followers are written here as well.
     */
    public static PowerManager.Channel of(CatalystMotor motor) {
        return amps -> {
            motor.setSupplyCurrentLimit(amps);
            for (TalonFX follower : motor.getFollowerTalonFXs()) {
                write(follower, amps);
            }
        };
    }

    /** Plain TalonFXs: the deploy's pair, the drive motors. */
    public static PowerManager.Channel of(TalonFX... motors) {
        TalonFX[] each = motors.clone();
        return amps -> {
            for (TalonFX motor : each) {
                write(motor, amps);
            }
        };
    }

    /** One motor's supply limit, its stator limit left as the motor has it. */
    static void write(TalonFX motor, double amps) {
        CurrentLimitsConfigs limits = new CurrentLimitsConfigs();
        StatusCode read = motor.getConfigurator().refresh(limits);
        if (!read.isOK()) {
            // Writing blind would put back whatever stator limit a fresh config holds.
            throw new IllegalStateException("id " + motor.getDeviceID() + ": current limits not read (" + read + ")");
        }
        limits.SupplyCurrentLimitEnable = true;
        limits.SupplyCurrentLimit = amps;
        StatusCode wrote = motor.getConfigurator().apply(limits);
        if (!wrote.isOK()) {
            throw new IllegalStateException("id " + motor.getDeviceID() + ": supply limit not written (" + wrote + ")");
        }
    }
}
