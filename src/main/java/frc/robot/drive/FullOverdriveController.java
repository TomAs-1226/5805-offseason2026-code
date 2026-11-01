package frc.robot.drive;

import frc.lib.catalyst.logging.CatalystLog;
import java.util.Locale;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.driverstation.GenericHID;
import org.wpilib.networktables.BooleanEntry;
import org.wpilib.networktables.NetworkTableInstance;

/**
 * Wires {@link FullOverdrive} to the robot: reads the DualKey and the dashboard's request, turns defend mode on and
 * off for it, and publishes its state for Catalyst Console.
 *
 * <p>Published (all under {@code /Catalyst/Drive/FullOverdrive/}): {@code State} (OFF, ACTIVE, COOLDOWN,
 * LOCKED_OUT), {@code Active}, {@code RemainingSeconds}, {@code DurationSeconds}, {@code CooldownRemainingSeconds},
 * {@code SpeedScale}, {@code EndReason}, {@code Denied} and {@code Available}. The one thing a dashboard may write is
 * {@code /Catalyst/Numbers/FullOverdrive/Request}: set it true and the robot clears it, then honours it only in
 * enabled teleop and only past the same battery guards.
 *
 * <p>It owns defend mode only while it is on: it never turns off a defend the driver set, and a driver who turns
 * defend off (the A button) cancels it.
 */
public final class FullOverdriveController {

    /** The DS slot the DualKey is locked to: slot 0 is the driver's pad. */
    public static final int PAD_PORT = 1;
    /** The DualKey's key 1, as the firmware reports it (buttons start at 1). */
    public static final int PAD_BUTTON = 1;
    /** Only a device with this in its name counts, so a spare pad in slot 1 cannot arm it. */
    static final String PAD_NAME = "dualkey";

    static final String REQUEST_KEY = "/Catalyst/Numbers/FullOverdrive/Request";
    private static final String OUT = "Drive/FullOverdrive/";

    private final FullOverdrive core = new FullOverdrive();
    private final BooleanSupplier padDown;
    private final BooleanSupplier takeDashboardRequest;
    private final BooleanSupplier defendOn;
    private final Consumer<Boolean> setDefend;
    private final DoubleSupplier batteryVolts;
    private final BooleanSupplier brownoutRisk;
    private final BooleanSupplier teleopEnabled;
    private final DoubleSupplier clock;
    private boolean ownsDefend;
    private double lastNow = Double.NaN;

    public FullOverdriveController(BooleanSupplier padDown, BooleanSupplier takeDashboardRequest,
            BooleanSupplier defendOn, Consumer<Boolean> setDefend, DoubleSupplier batteryVolts,
            BooleanSupplier brownoutRisk, BooleanSupplier teleopEnabled, DoubleSupplier clock) {
        this.padDown = padDown;
        this.takeDashboardRequest = takeDashboardRequest;
        this.defendOn = defendOn;
        this.setDefend = setDefend;
        this.batteryVolts = batteryVolts;
        this.brownoutRisk = brownoutRisk;
        this.teleopEnabled = teleopEnabled;
        this.clock = clock;
    }

    /** The DualKey's key 1: connected, named like the DualKey, and down. A button no device answers is up. */
    public static BooleanSupplier dualKeyPad(int port) {
        GenericHID hid = new Gamepad(port).getHID();
        return () -> hid.isConnected() && hid.getName().toLowerCase(Locale.ROOT).contains(PAD_NAME)
                && hid.getRawButton(PAD_BUTTON);
    }

    /**
     * The dashboard's request: true once per write, and cleared so it cannot wait around for an enable. A stale true
     * left on the server is cleared at construction.
     */
    public static BooleanSupplier dashboardRequest() {
        BooleanEntry entry = NetworkTableInstance.getDefault().getBooleanTopic(REQUEST_KEY).getEntry(false);
        entry.set(false);
        return () -> {
            boolean asked = entry.get();
            if (asked) {
                entry.set(false);
            }
            return asked;
        };
    }

    /** Once a loop. */
    public void periodic() {
        double now = clock.getAsDouble();
        lastNow = now;
        boolean teleop = teleopEnabled.getAsBoolean();
        boolean defend = defendOn.getAsBoolean();
        double volts = batteryVolts.getAsDouble();
        boolean risk = brownoutRisk.getAsBoolean();

        if (ownsDefend && !defend) {
            // The driver turned defend off, or the op mode ended and took it with it.
            if (teleop) {
                core.cancelByDriver(now);
            }
            ownsDefend = false;
        }
        boolean defendByDriver = defend && !ownsDefend;
        boolean on = core.update(now, padDown.getAsBoolean(), takeDashboardRequest.getAsBoolean(), teleop,
                defendByDriver, volts, risk);
        if (on && !ownsDefend) {
            ownsDefend = true;
            setDefend.accept(true);
        } else if (!on && ownsDefend) {
            ownsDefend = false;
            setDefend.accept(false);
        }

        CatalystLog.log(OUT + "State", core.state().name());
        CatalystLog.log(OUT + "Active", core.active());
        CatalystLog.log(OUT + "RemainingSeconds", core.remainingSeconds(now));
        CatalystLog.log(OUT + "DurationSeconds", FullOverdrive.DURATION_S);
        CatalystLog.log(OUT + "CooldownRemainingSeconds", core.cooldownRemainingSeconds(now));
        CatalystLog.log(OUT + "SpeedScale", core.speedScale(now));
        CatalystLog.log(OUT + "EndReason", core.endReason() == FullOverdrive.EndReason.NONE ? ""
                : core.endReason().name());
        CatalystLog.log(OUT + "Denied", core.denied() == FullOverdrive.Denied.NONE ? "" : core.denied().name());
        CatalystLog.log(OUT + "Available", core.available(teleop, defend && !ownsDefend, volts, risk));
    }

    /** What to multiply the driver's speed by this loop: below 1 only while recovering from a run. */
    public double speedScale() {
        return Double.isNaN(lastNow) ? 1.0 : core.speedScale(lastNow);
    }

    public FullOverdrive core() {
        return core;
    }

    public boolean ownsDefend() {
        return ownsDefend;
    }
}
