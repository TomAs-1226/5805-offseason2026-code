package frc.robot.power;

import frc.lib.catalyst.logging.CatalystLog;
import java.util.EnumMap;
import java.util.Map;
import java.util.concurrent.Executor;
import java.util.concurrent.Executors;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;

/**
 * Shares Numbers' battery between its mechanisms: team 581's PowerManager for this robot, on Catalyst's motors.
 *
 * <p>RobotManager and the autos {@link #request} a {@link PowerState} for what the robot is doing, and two held
 * buttons lay one over it while held: {@linkplain #setTurbo overdrive} and {@linkplain #setPrioritizeIntake the
 * operator's intake priority}. Overdrive wins over intake priority, both win over the request, and letting go gives
 * back what was requested. (581 goes to IDLE on release, whatever RobotManager asked for meanwhile.)
 *
 * <p>A limit changes by a configuration write that each motor acknowledges, a few milliseconds a motor and some twenty
 * motors in all, so the writes happen off the main loop, as 581's do: on one background thread, in order, only the
 * limits that changed, and only the newest state when requests come faster than the writes.
 */
public final class PowerManager {

    /** What draws the current: one channel each, in {@link PowerState#limits()} order. */
    public enum Load { SHOOTER, INTAKE, DEPLOY, HOOD, FEEDER, CONVEYOR, DRIVE }

    /** Sets one load's supply-current limit, A per motor. It may block while the motors acknowledge. */
    @FunctionalInterface
    public interface Channel {
        void applySupplyLimit(double amps);
    }

    private final Map<Load, Channel> channels;
    private final Executor writer;

    // The main loop's.
    private PowerState requested = PowerState.IDLE;
    private boolean turbo;
    private boolean prioritizeIntake;
    private PowerState scheduled;

    // Handed to the writer.
    private final AtomicReference<PowerState> pending = new AtomicReference<>();
    private final AtomicBoolean writing = new AtomicBoolean();

    // The writer's; volatile where the main loop reads them.
    private final double[] written = new double[Load.values().length];
    private volatile PowerState applied;
    private volatile boolean incomplete;
    private volatile int failures;
    private volatile String lastFailure = "";

    /** A write that failed is tried again this many loops later (a second), not every loop. */
    static final int RETRY_LOOPS = 50;
    private int loopsSinceRetry;

    /** Writes on its own background thread. Loads with no channel are left alone. */
    public PowerManager(Map<Load, Channel> channels) {
        this(channels, Executors.newSingleThreadExecutor(r -> {
            Thread t = new Thread(r, "PowerManager");
            t.setDaemon(true);
            return t;
        }));
    }

    /** Writes on {@code writer}: a direct executor in tests. */
    public PowerManager(Map<Load, Channel> channels, Executor writer) {
        this.channels = new EnumMap<>(Load.class);
        this.channels.putAll(channels);
        this.writer = writer;
        java.util.Arrays.fill(written, Double.NaN);
    }

    /** What the robot is doing, for RobotManager and the autos. */
    public void request(PowerState state) {
        if (state != null) {
            requested = state;
            schedule();
        }
    }

    /** Overdrive, while it is engaged. */
    public void setTurbo(boolean on) {
        turbo = on;
        schedule();
    }

    /** The intake's priority on the current (581: operator left bumper), while the intake overdrive is held. */
    public void setPrioritizeIntake(boolean on) {
        prioritizeIntake = on;
        schedule();
    }

    /** Whether the intake has been given the current ({@link #setPrioritizeIntake}). */
    public boolean prioritizeIntake() {
        return prioritizeIntake;
    }

    public PowerState requested() {
        return requested;
    }

    /** The state the limits are being set to: overdrive, else intake priority, else the request. */
    public PowerState target() {
        return turbo ? PowerState.TURBO : prioritizeIntake ? PowerState.PRIORITIZE_INTAKE : requested;
    }

    /** The state whose limits were last written in full; null before the first. */
    public PowerState applied() {
        return applied;
    }

    /** Writes that threw, since start. */
    public int failures() {
        return failures;
    }

    /**
     * Once a loop: writes the first state if nothing has yet, tries a failed write again once a second (a limit left
     * at turbo's 5 A would starve the intake until the next change of state), and logs.
     */
    public void periodic() {
        schedule();
        if (incomplete && ++loopsSinceRetry >= RETRY_LOOPS && !writing.get()) {
            loopsSinceRetry = 0;
            pending.set(scheduled);
            if (writing.compareAndSet(false, true)) {
                writer.execute(this::drain);
            }
        }
        CatalystLog.log("PowerManager/Requested", requested.name());
        CatalystLog.log("PowerManager/Target", target().name());
        PowerState a = applied;
        CatalystLog.log("PowerManager/Applied", a == null ? "" : a.name());
        CatalystLog.log("PowerManager/Turbo", turbo);
        CatalystLog.log("PowerManager/ApplyFailures", (double) failures);
        CatalystLog.log("PowerManager/LastFailure", lastFailure);
    }

    private void schedule() {
        PowerState t = target();
        if (t == scheduled) {
            return;
        }
        scheduled = t;
        pending.set(t);
        if (writing.compareAndSet(false, true)) {
            writer.execute(this::drain);
        }
    }

    private void drain() {
        try {
            PowerState s;
            while ((s = pending.getAndSet(null)) != null) {
                write(s);
            }
        } finally {
            writing.set(false);
            // A request that arrived between the last look and the flag coming down would be stranded: look again.
            if (pending.get() != null && writing.compareAndSet(false, true)) {
                writer.execute(this::drain);
            }
        }
    }

    private void write(PowerState s) {
        double[] limits = s.limits();
        boolean complete = true;
        // Every cut before any raise, so the budget is never over while a change is half written: turbo cuts the
        // mechanisms before it raises the drive, and letting go lowers the drive before they get theirs back.
        for (boolean cuts : new boolean[] {true, false}) {
            for (Load load : Load.values()) {
                Channel channel = channels.get(load);
                double amps = limits[load.ordinal()];
                double was = written[load.ordinal()];
                if (channel == null || amps == was || (amps < was) != cuts) {
                    continue;
                }
                try {
                    channel.applySupplyLimit(amps);
                    written[load.ordinal()] = amps;
                } catch (RuntimeException e) {
                    // Left unwritten, so the retry and the next state both try it again; the rest still get theirs.
                    written[load.ordinal()] = Double.NaN;
                    complete = false;
                    failures++;
                    lastFailure = load + ": " + e.getMessage();
                }
            }
        }
        applied = s;
        incomplete = !complete;
    }
}
