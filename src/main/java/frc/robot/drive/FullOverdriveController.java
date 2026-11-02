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
 * Wires {@link FullOverdrive} to the robot: reads the DualKey, turns defend mode on and
 * off for it, and publishes its state for Catalyst Console.
 *
 * <p>Published (all under {@code /Catalyst/Drive/FullOverdrive/}): {@code State} (OFF, ACTIVE, COOLDOWN,
 * LOCKED_OUT), {@code Active}, {@code RemainingSeconds}, {@code DurationSeconds}, {@code CooldownRemainingSeconds},
 * {@code SpeedScale}, {@code EndReason}, {@code Denied}, {@code Available}, and the DualKey's {@code PadPort}, {@code PadName} and
 * {@code PadButtonsDown}. A dashboard's {@code /Catalyst/Numbers/FullOverdrive/Request} is cleared and ignored:
 * only a held key runs it.
 *
 * <p>It owns defend mode only while it is on: it never turns off a defend the driver set, and a driver who turns
 * defend off (the A button) cancels it.
 */
public final class FullOverdriveController {

    /** The DS slot the DualKey is meant to sit in: slot 0 is the driver's pad. Any slot is found by name. */
    public static final int PAD_PORT = 1;
    /** Only a device with this in its name counts, so a spare pad cannot arm it. */
    static final String PAD_NAME = "dualkey";
    /** The Driver Station's six joystick slots. */
    private static final int DS_PORTS = 6;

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

    /**
     * Any key of the DualKey down: the first connected device named like the DualKey, in whichever slot,
     * {@code preferredPort} first. Every key counts: the 2027 Driver Station numbers buttons from 0, and the
     * firmware's key 1 arrives as button 0. Its slot, name and keys are published for the pit.
     */
    public static BooleanSupplier dualKeyPad(int preferredPort) {
        GenericHID[] slots = new GenericHID[DS_PORTS];
        for (int i = 0; i < DS_PORTS; i++) {
            slots[i] = new Gamepad(i).getHID();
        }
        return () -> {
            // What Systemcore delivers for every slot, for the pit: name|connected|buttons|axes|povs.
            String[] seen = new String[DS_PORTS];
            for (int i = 0; i < DS_PORTS; i++) {
                GenericHID hid = slots[i];
                seen[i] = hid.getName() + "|" + hid.isConnected() + "|" + Long.toHexString(hid.getButtonsAvailable())
                        + "|" + Integer.toHexString(hid.getAxesAvailable()) + "|" + Integer.toHexString(hid.getPOVsAvailable());
            }
            CatalystLog.log(OUT + "Slots", seen);
            for (int k = 0; k < DS_PORTS; k++) {
                int port = (preferredPort + k) % DS_PORTS;
                GenericHID hid = slots[port];
                if (!hid.isConnected() || !isDualKey(hid.getName(), hid.getButtonsAvailable(), hid.getPOVsAvailable())) {
                    continue;
                }
                long available = hid.getButtonsAvailable();
                long down = 0;
                for (int b = 0; b < Long.SIZE; b++) {
                    if ((available & (1L << b)) != 0 && hid.getRawButton(b)) {
                        down |= 1L << b;
                    }
                }
                CatalystLog.log(OUT + "PadPort", port);
                CatalystLog.log(OUT + "PadName", hid.getName());
                CatalystLog.log(OUT + "PadButtonsDown", down);
                return down != 0;
            }
            CatalystLog.log(OUT + "PadPort", -1);
            return false;
        };
    }

    /** The DualKey firmware's report: 16 buttons and no POV, where an Xbox-style pad has 10 and a POV. */
    static final long PAD_BUTTONS = 0xffffL;

    /**
     * Whether a slot holds the DualKey. By name where the Driver Station passes one; Systemcore passes no
     * names from the NI Driver Station (2026-11-01: every slot's name empty), so a nameless slot with the
     * DualKey's 16 buttons and no POV counts too.
     */
    static boolean isDualKey(String name, long buttonsAvailable, int povsAvailable) {
        if (name != null && !name.isEmpty()) {
            return name.toLowerCase(Locale.ROOT).contains(PAD_NAME);
        }
        return buttonsAvailable == PAD_BUTTONS && povsAvailable == 0;
    }

    /**
     * The dashboard's request, cleared and ignored: full overdrive runs only while a DualKey key is held, never
     * from a one-off request that would keep it on with nothing held (Thomas, 2026-11-01). Clearing it keeps a
     * dashboard from showing a request as pending.
     */
    public static BooleanSupplier ignoredDashboardRequest() {
        BooleanEntry entry = NetworkTableInstance.getDefault().getBooleanTopic(REQUEST_KEY).getEntry(false);
        entry.set(false);
        return () -> {
            if (entry.get()) {
                entry.set(false);
            }
            return false;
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
