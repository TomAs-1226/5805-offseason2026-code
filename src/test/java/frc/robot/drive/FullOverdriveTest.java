package frc.robot.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.drive.FullOverdrive.Denied;
import frc.robot.drive.FullOverdrive.EndReason;
import frc.robot.drive.FullOverdrive.State;
import org.junit.jupiter.api.Test;

class FullOverdriveTest {

    private static final double GOOD = 12.4;
    private static final double DT = 0.02;

    /** Teleop-enabled, healthy battery, nobody pressing: one 20 ms loop at {@code t}. */
    private static boolean idle(FullOverdrive o, double t) {
        return o.update(t, false, false, true, false, GOOD, false);
    }

    /** Pad held, teleop-enabled, healthy battery: one loop at {@code t}. */
    private static boolean held(FullOverdrive o, double t) {
        return o.update(t, true, false, true, false, GOOD, false);
    }

    /** Holds the pad from {@code t} until it arms; returns the time it armed, or NaN. */
    private static double holdToArm(FullOverdrive o, double t, double volts) {
        for (double x = t; x <= t + 1.0; x += DT) {
            if (o.update(x, true, false, true, false, volts, false)) {
                return x;
            }
        }
        return Double.NaN;
    }

    /** Starts a run from the dashboard at {@code t}, which does not need the pad held. */
    private static void dashboardArm(FullOverdrive o, double t) {
        assertTrue(o.update(t, false, true, true, false, GOOD, false));
    }

    @Test
    void aContactBounceDoesNothing() {
        FullOverdrive o = new FullOverdrive();
        double t = 0;
        for (; t < FullOverdrive.HOLD_TO_ARM_S - 0.05; t += DT) {
            assertFalse(held(o, t));
        }
        assertFalse(idle(o, t), "let go before the hold is up");
        assertEquals(State.OFF, o.state());
    }

    @Test
    void itRunsWhileHeldAndEndsWhenLetGo() {
        FullOverdrive o = new FullOverdrive();
        double armed = holdToArm(o, 0, GOOD);
        assertEquals(FullOverdrive.HOLD_TO_ARM_S, armed, DT);
        assertEquals(State.ACTIVE, o.state());
        double t = armed;
        for (; t < armed + 4.0; t += DT) {
            assertTrue(held(o, t), "held at " + (t - armed));
        }
        assertFalse(idle(o, t), "let go");
        assertEquals(EndReason.RELEASED, o.endReason());
        assertEquals(State.COOLDOWN, o.state());
        assertEquals(4.0, o.cooldownRemainingSeconds(t), DT * 2, "recovers for as long as it ran");
    }

    @Test
    void aHeldPadStillStopsAtTheTimeLimitAndDoesNotRestartWhileHeld() {
        FullOverdrive o = new FullOverdrive();
        double armed = holdToArm(o, 0, GOOD);
        assertEquals(FullOverdrive.DURATION_S, o.remainingSeconds(armed), 1e-9);
        double t = armed;
        for (; t < armed + FullOverdrive.DURATION_S - DT; t += DT) {
            assertTrue(held(o, t), "still on at " + (t - armed));
        }
        t += 2 * DT;
        assertFalse(held(o, t), "timed out");
        assertEquals(EndReason.TIMEOUT, o.endReason());
        assertEquals(FullOverdrive.MAX_RECOVERY_S, o.cooldownRemainingSeconds(t), 0.1);
        // Held right through the recovery: that press is spent, so it waits for a new one.
        for (t += DT; t < armed + FullOverdrive.DURATION_S + FullOverdrive.MAX_RECOVERY_S + 2; t += DT) {
            assertFalse(held(o, t));
        }
        assertEquals(State.OFF, o.state());
        idle(o, t);
        assertFalse(Double.isNaN(holdToArm(o, t + DT, GOOD)), "a new press starts it");
    }

    @Test
    void theSpeedEasesToEightyPercentWhileItRecoversThenComesBack() {
        FullOverdrive o = new FullOverdrive();
        double armed = holdToArm(o, 0, GOOD);
        assertEquals(1.0, o.speedScale(armed), 0.0);
        double t = armed;
        for (; t < armed + 6.0; t += DT) {
            held(o, t);
            assertEquals(1.0, o.speedScale(t), 0.0, "full speed while on");
        }
        double ended = t;
        idle(o, ended);
        assertEquals(1.0, o.speedScale(ended), 1e-9, "no lurch the moment it ends");
        double halfway = ended + FullOverdrive.RECOVERY_EASE_S / 2;
        idle(o, halfway);
        assertEquals((1.0 + FullOverdrive.RECOVERY_SPEED_SCALE) / 2, o.speedScale(halfway), 1e-9);
        double eased = ended + FullOverdrive.RECOVERY_EASE_S + DT;
        idle(o, eased);
        assertEquals(FullOverdrive.RECOVERY_SPEED_SCALE, o.speedScale(eased), 1e-9);
        double almost = ended + 6.0 - 0.1;
        idle(o, almost);
        assertEquals(FullOverdrive.RECOVERY_SPEED_SCALE, o.speedScale(almost), 1e-9);
        double after = ended + 6.0 + 0.1;
        idle(o, after);
        assertEquals(State.OFF, o.state());
        assertEquals(1.0, o.speedScale(after), 0.0);
    }

    @Test
    void theRecoveryIsAtMostTenSecondsAndBlocksARestart() {
        FullOverdrive o = new FullOverdrive();
        double armed = holdToArm(o, 0, GOOD);
        double t = armed + FullOverdrive.DURATION_S + DT;
        assertFalse(idle(o, t));
        assertTrue(Double.isNaN(holdToArm(o, t + 0.5, GOOD)), "recovering");
        assertEquals(Denied.COOLDOWN, o.denied());
        t += FullOverdrive.MAX_RECOVERY_S + 2.0;
        idle(o, t);
        assertEquals(State.OFF, o.state());
        assertFalse(Double.isNaN(holdToArm(o, t + DT, GOOD)), "ready again");
        assertEquals(Denied.NONE, o.denied());
    }

    @Test
    void theDashboardRequestRunsUntilTheLimitOrAPressButNotOutsideTeleop() {
        FullOverdrive o = new FullOverdrive();
        assertFalse(o.update(0, false, true, false, false, GOOD, false), "disabled");
        assertEquals(Denied.NOT_TELEOP, o.denied());
        dashboardArm(o, 0.02);
        assertEquals(State.ACTIVE, o.state());
        assertTrue(idle(o, 3.0), "nobody holds anything and it stays on");
        assertFalse(o.update(3.02, true, false, true, false, GOOD, false), "a press ends it");
        assertEquals(EndReason.DRIVER_CANCEL, o.endReason());
        assertEquals(3.0, o.cooldownRemainingSeconds(3.02), DT * 2);
    }

    @Test
    void theDriverTurningDefendOffCancels() {
        FullOverdrive o = new FullOverdrive();
        double armed = holdToArm(o, 0, GOOD);
        o.cancelByDriver(armed + 1.0);
        assertEquals(EndReason.DRIVER_CANCEL, o.endReason());
        assertFalse(o.active());
        assertEquals(1.0, o.cooldownRemainingSeconds(armed + 1.0), 1e-9);
    }

    @Test
    void disablingEndsItAndForgetsTheRecovery() {
        FullOverdrive o = new FullOverdrive();
        double armed = holdToArm(o, 0, GOOD);
        assertFalse(o.update(armed + 1.0, false, false, false, false, GOOD, false));
        assertEquals(EndReason.DISABLED, o.endReason());
        assertEquals(State.OFF, o.state());
        assertEquals(0.0, o.remainingSeconds(armed + 1.0), 0.0);
        // Straight into the next enable: off, ready, full speed, nothing carried over.
        assertEquals(0.0, o.cooldownRemainingSeconds(armed + 1.0), 0.0);
        assertEquals(1.0, o.speedScale(armed + 1.0), 0.0);
        assertFalse(Double.isNaN(holdToArm(o, armed + 2.0, GOOD)));
    }

    @Test
    void aPressWhileDisabledIsRefusedAndStaysRefusedAfterEnable() {
        FullOverdrive o = new FullOverdrive();
        for (double t = 0; t < 1.0; t += DT) {
            assertFalse(o.update(t, true, false, false, false, GOOD, false));
        }
        assertEquals(Denied.NOT_TELEOP, o.denied());
        // Enabled with the pad still down from before: that press was already spent.
        for (double t = 1.0; t < 1.5; t += DT) {
            assertFalse(held(o, t));
        }
        assertEquals(State.OFF, o.state());
    }

    @Test
    void itWillNotStartOnATiredBattery() {
        FullOverdrive o = new FullOverdrive();
        assertTrue(Double.isNaN(holdToArm(o, 0, FullOverdrive.MIN_START_VOLTS - 0.1)));
        assertEquals(Denied.BATTERY_LOW, o.denied());
        assertEquals(State.OFF, o.state());
        idle(o, 4.0); // let go: the refused hold was spent
        assertFalse(Double.isNaN(holdToArm(o, 5.0, FullOverdrive.MIN_START_VOLTS)), "exactly the minimum starts");
    }

    @Test
    void itWillNotStartWithoutABatteryReadingOrOnABrownoutWarning() {
        FullOverdrive o = new FullOverdrive();
        assertTrue(Double.isNaN(holdToArm(o, 0, Double.NaN)));
        assertEquals(Denied.NO_BATTERY_READING, o.denied());
        for (double t = 2; t < 3; t += DT) {
            assertFalse(o.update(t, false, true, true, false, GOOD, true));
        }
        assertEquals(Denied.BROWNOUT_RISK, o.denied());
    }

    @Test
    void itWillNotStartWhileTheDriverHasDefendOn() {
        FullOverdrive o = new FullOverdrive();
        assertFalse(o.update(0, false, true, true, true, GOOD, false));
        assertEquals(Denied.DEFEND_ALREADY_ON, o.denied());
    }

    @Test
    void aBrownoutWarningCutsItAndLocksItOutAtTheRecoverySpeed() {
        FullOverdrive o = new FullOverdrive();
        double armed = holdToArm(o, 0, GOOD);
        double t = armed + 2.0;
        assertFalse(o.update(t, true, false, true, false, GOOD, true), "cut although still held");
        assertEquals(EndReason.BROWNOUT_RISK, o.endReason());
        assertEquals(State.LOCKED_OUT, o.state());
        assertEquals(FullOverdrive.LOCKOUT_S, o.cooldownRemainingSeconds(t), DT);
        assertFalse(o.available(true, false, GOOD, false));
        // The lockout is longer than any recovery, and slow for all of it.
        t += FullOverdrive.MAX_RECOVERY_S + 1;
        idle(o, t);
        assertEquals(State.LOCKED_OUT, o.state());
        assertEquals(FullOverdrive.RECOVERY_SPEED_SCALE, o.speedScale(t), 1e-9);
        t += FullOverdrive.LOCKOUT_S;
        idle(o, t);
        assertEquals(State.OFF, o.state());
        assertEquals(1.0, o.speedScale(t), 0.0);
        assertTrue(o.available(true, false, GOOD, false));
    }

    @Test
    void aSagUnderTheFloorCutsItOnlyOnceItHasLasted() {
        FullOverdrive o = new FullOverdrive();
        double armed = holdToArm(o, 0, GOOD);
        double t = armed + 1.0;
        double low = FullOverdrive.CUT_VOLTS - 0.5;
        // A blip shorter than the debounce, then recovery: acceleration, not a dead battery.
        assertTrue(o.update(t, true, false, true, false, low, false));
        assertTrue(o.update(t + 0.05, true, false, true, false, GOOD, false));
        t += 0.2;
        // A sag that persists.
        assertTrue(o.update(t, true, false, true, false, low, false));
        assertTrue(o.update(t + 0.1, true, false, true, false, low, false));
        assertFalse(o.update(t + FullOverdrive.CUT_DEBOUNCE_S + 0.01, true, false, true, false, low, false));
        assertEquals(EndReason.BATTERY_LOW, o.endReason());
        assertEquals(State.LOCKED_OUT, o.state());
    }

    @Test
    void aLostBatteryReadingWhileOnCountsAsLow() {
        FullOverdrive o = new FullOverdrive();
        double armed = holdToArm(o, 0, GOOD);
        double t = armed + 1.0;
        assertTrue(o.update(t, true, false, true, false, Double.NaN, false));
        assertFalse(o.update(t + FullOverdrive.CUT_DEBOUNCE_S + 0.01, true, false, true, false, Double.NaN, false));
        assertEquals(EndReason.BATTERY_LOW, o.endReason());
    }

    @Test
    void theEndReasonSurvivesUntilTheNextRunStarts() {
        FullOverdrive o = new FullOverdrive();
        double armed = holdToArm(o, 0, GOOD);
        double t = armed + 2.0;
        idle(o, t);
        assertEquals(EndReason.RELEASED, o.endReason());
        t += FullOverdrive.MAX_RECOVERY_S + 1;
        idle(o, t);
        assertEquals(EndReason.RELEASED, o.endReason(), "still the last run's");
        holdToArm(o, t + DT, GOOD);
        assertEquals(EndReason.NONE, o.endReason());
    }
}
