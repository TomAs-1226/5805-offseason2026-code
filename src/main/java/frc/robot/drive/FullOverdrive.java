package frc.robot.drive;

/**
 * Full overdrive: for up to {@value #DURATION_S} seconds the robot is in defend mode with the whole battery
 * given to the drive (the power manager's TURBO state and the drivetrain's top speed), then it gives it back by
 * itself. Thomas's request, 2026-10-31: "literally full on defensive mode, unlock all drive power, with a 15 second
 * limit".
 *
 * <p>This class is the guard and the clock, and nothing else. It does not drive anything: the caller turns defend
 * mode on while {@link #update} returns true and off when it returns false, so everything defend mode already does
 * (the mechanisms stopped and deaf to their buttons, the drive on TURBO) is the only thing that changes.
 *
 * <p>The rules, every one of which ends it or refuses it:
 * <ul>
 *   <li>Enabled teleop only. Disabled or autonomous ends it at once and forgets the cooldown, so every enable starts
 *       with it off and ready.
 *   <li>A press of the pad has to be held {@value #HOLD_TO_ARM_S} s before it arms, so a bumped key does nothing.
 *       The dashboard's request is already a deliberate hold, so it arms at once. A later press while it is on
 *       cancels it.
 *   <li>The battery: it will not start below {@value #MIN_START_VOLTS} V, and ends if the brownout monitor predicts
 *       a brownout, or the battery sits under {@value #CUT_VOLTS} V for {@value #CUT_DEBOUNCE_S} s. A battery cut
 *       locks it out for {@value #LOCKOUT_S} s; a timeout cools it down for {@value #COOLDOWN_S} s.
 *   <li>It does not start while the driver already has defend mode on (the A button), and it never turns defend
 *       mode off if it did not turn it on.
 * </ul>
 *
 * <p>Pure: time and every input are passed in, so the tests can walk it through a whole run.
 */
public final class FullOverdrive {

    /** How long one run may last, s. */
    public static final double DURATION_S = 15.0;
    /** Cooldown after a timeout, s. */
    public static final double COOLDOWN_S = 20.0;
    /** Cooldown after the driver cancels it, s: only enough to stop a bounce re-arming it. */
    public static final double CANCEL_COOLDOWN_S = 3.0;
    /** Lockout after the battery ended it, s. */
    public static final double LOCKOUT_S = 30.0;
    /** The key has to be held this long to arm, s. */
    public static final double HOLD_TO_ARM_S = 0.3;
    /** It will not start below this battery voltage. */
    public static final double MIN_START_VOLTS = 11.5;
    /** It ends when the battery sits under this voltage for {@link #CUT_DEBOUNCE_S}. */
    public static final double CUT_VOLTS = 8.5;
    /** A sag this short is acceleration, not a failing battery, s. */
    public static final double CUT_DEBOUNCE_S = 0.15;

    public enum State { OFF, ACTIVE, COOLDOWN, LOCKED_OUT }

    /** Why the last run ended; {@link #NONE} until one has. */
    public enum EndReason { NONE, TIMEOUT, BATTERY_LOW, BROWNOUT_RISK, DISABLED, DRIVER_CANCEL }

    /** Why the last arm attempt was refused; it stays until a run starts. */
    public enum Denied { NONE, NOT_TELEOP, COOLDOWN, DEFEND_ALREADY_ON, BATTERY_LOW, BROWNOUT_RISK, NO_BATTERY_READING }

    private State state = State.OFF;
    private EndReason endReason = EndReason.NONE;
    private Denied denied = Denied.NONE;
    private double startedAt;
    private double lockedUntil;
    private double holdSince = Double.NaN;
    private boolean holdSpent;
    private boolean padWasDown;
    private double lowSince = Double.NaN;

    /**
     * One loop.
     *
     * @param now            monotonic seconds
     * @param padDown        the DualKey is down right now (level, not edge)
     * @param dashboardArm   the dashboard asked this loop (a pulse)
     * @param teleopEnabled  enabled in teleop
     * @param defendByDriver defend mode is on and this did not turn it on
     * @param batteryVolts   battery voltage now; non-finite counts as no reading
     * @param brownoutRisk   the brownout monitor predicts a brownout
     * @return whether full overdrive is on after this loop
     */
    public boolean update(double now, boolean padDown, boolean dashboardArm, boolean teleopEnabled,
            boolean defendByDriver, double batteryVolts, boolean brownoutRisk) {
        boolean padEdge = padDown && !padWasDown;
        padWasDown = padDown;

        // The key is held long enough once per press: let go and press again to arm again.
        boolean heldLongEnough = false;
        if (padDown) {
            if (Double.isNaN(holdSince)) {
                holdSince = now;
            }
            if (!holdSpent && now - holdSince >= HOLD_TO_ARM_S) {
                heldLongEnough = true;
                holdSpent = true;
            }
        } else {
            holdSince = Double.NaN;
            holdSpent = false;
        }

        if (!teleopEnabled) {
            if (state == State.ACTIVE) {
                endReason = EndReason.DISABLED;
            }
            // Every enable starts with it off and ready.
            state = State.OFF;
            lowSince = Double.NaN;
            if (padEdge || dashboardArm || heldLongEnough) {
                denied = Denied.NOT_TELEOP;
            }
            return false;
        }

        boolean batteryKnown = Double.isFinite(batteryVolts);

        if (state == State.ACTIVE) {
            if (brownoutRisk) {
                end(now, EndReason.BROWNOUT_RISK, State.LOCKED_OUT, LOCKOUT_S);
            } else if (!batteryKnown || batteryVolts < CUT_VOLTS) {
                if (Double.isNaN(lowSince)) {
                    lowSince = now;
                }
                if (now - lowSince >= CUT_DEBOUNCE_S) {
                    end(now, EndReason.BATTERY_LOW, State.LOCKED_OUT, LOCKOUT_S);
                }
            } else {
                lowSince = Double.NaN;
            }
            if (state == State.ACTIVE && padEdge) {
                end(now, EndReason.DRIVER_CANCEL, State.COOLDOWN, CANCEL_COOLDOWN_S);
            } else if (state == State.ACTIVE && now - startedAt >= DURATION_S) {
                end(now, EndReason.TIMEOUT, State.COOLDOWN, COOLDOWN_S);
            }
            return state == State.ACTIVE;
        }

        if (state != State.OFF && now >= lockedUntil) {
            state = State.OFF;
        }

        boolean wantsOn = heldLongEnough || dashboardArm;
        if (wantsOn) {
            denied = refusal(batteryKnown, batteryVolts, brownoutRisk, defendByDriver);
            if (denied == Denied.NONE) {
                state = State.ACTIVE;
                startedAt = now;
                lowSince = Double.NaN;
                endReason = EndReason.NONE;
                return true;
            }
        }
        return false;
    }

    private Denied refusal(boolean batteryKnown, double volts, boolean brownoutRisk, boolean defendByDriver) {
        if (state != State.OFF) {
            return Denied.COOLDOWN;
        }
        if (defendByDriver) {
            return Denied.DEFEND_ALREADY_ON;
        }
        if (!batteryKnown) {
            return Denied.NO_BATTERY_READING;
        }
        if (brownoutRisk) {
            return Denied.BROWNOUT_RISK;
        }
        if (volts < MIN_START_VOLTS) {
            return Denied.BATTERY_LOW;
        }
        return Denied.NONE;
    }

    private void end(double now, EndReason reason, State next, double holdS) {
        endReason = reason;
        state = next;
        lockedUntil = now + holdS;
        lowSince = Double.NaN;
    }

    /** The driver turned defend mode off while this had it on: that is a cancel. */
    public void cancelByDriver(double now) {
        if (state == State.ACTIVE) {
            end(now, EndReason.DRIVER_CANCEL, State.COOLDOWN, CANCEL_COOLDOWN_S);
        }
    }

    public State state() {
        return state;
    }

    public boolean active() {
        return state == State.ACTIVE;
    }

    public EndReason endReason() {
        return endReason;
    }

    public Denied denied() {
        return denied;
    }

    /** Seconds left of the run: {@value #DURATION_S} falling to 0 while active, 0 otherwise. */
    public double remainingSeconds(double now) {
        return state == State.ACTIVE ? Math.max(0.0, DURATION_S - (now - startedAt)) : 0.0;
    }

    /** Seconds until it can be armed again; 0 unless cooling down or locked out. */
    public double cooldownRemainingSeconds(double now) {
        return state == State.COOLDOWN || state == State.LOCKED_OUT ? Math.max(0.0, lockedUntil - now) : 0.0;
    }

    /** Whether a press would arm it now. */
    public boolean available(boolean teleopEnabled, boolean defendByDriver, double batteryVolts,
            boolean brownoutRisk) {
        return teleopEnabled && state == State.OFF
                && refusal(Double.isFinite(batteryVolts), batteryVolts, brownoutRisk, defendByDriver) == Denied.NONE;
    }
}
