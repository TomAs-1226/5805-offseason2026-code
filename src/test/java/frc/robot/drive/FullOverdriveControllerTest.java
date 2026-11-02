package frc.robot.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.drive.FullOverdrive.EndReason;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class FullOverdriveControllerTest {

    private static final double DT = 0.02;

    private double now;
    private boolean pad;
    private boolean request;
    private boolean defend;
    private boolean teleop = true;
    private double volts = 12.4;
    private boolean risk;
    private int defendOnCalls;
    private int defendOffCalls;
    private FullOverdriveController c;

    @BeforeEach
    void setUp() {
        c = new FullOverdriveController(() -> pad, () -> {
            boolean r = request;
            request = false;
            return r;
        }, () -> defend, on -> {
            defend = on;
            if (on) {
                defendOnCalls++;
            } else {
                defendOffCalls++;
            }
        }, () -> volts, () -> risk, () -> teleop, () -> now);
    }

    private void run(double seconds) {
        for (double end = now + seconds; now < end; now += DT) {
            c.periodic();
        }
    }

    @Test
    void defendIsOnOnlyWhileTheKeyIsHeldThenTheSpeedRecovers() {
        assertEquals(1.0, c.speedScale(), 0.0);
        pad = true;
        run(FullOverdrive.HOLD_TO_ARM_S + 0.1);
        assertTrue(defend);
        assertTrue(c.ownsDefend());
        run(4.0);
        assertTrue(defend, "still held");
        assertEquals(1.0, c.speedScale(), 0.0, "full speed while on");
        pad = false;
        run(DT * 2);
        assertFalse(defend, "let go");
        assertEquals(EndReason.RELEASED, c.core().endReason());
        run(FullOverdrive.RECOVERY_EASE_S + 0.1);
        assertEquals(FullOverdrive.RECOVERY_SPEED_SCALE, c.speedScale(), 1e-9, "held to 80% while it recovers");
        run(4.0);
        assertEquals(1.0, c.speedScale(), 0.0, "recovered after as long as it ran");
        assertEquals(1, defendOnCalls);
        assertEquals(1, defendOffCalls);
    }

    @Test
    void aHeldKeyStillStopsAtFifteenSeconds() {
        pad = true;
        run(FullOverdrive.HOLD_TO_ARM_S + FullOverdrive.DURATION_S - 1.0);
        assertTrue(defend);
        run(2.0);
        assertFalse(defend);
        assertEquals(EndReason.TIMEOUT, c.core().endReason());
    }

    @Test
    void theDualKeyIsKnownByNameOrByItsSixteenButtonsWhenSystemcorePassesNoName() {
        assertTrue(FullOverdriveController.isDualKey("DualKey FRC Pad", 0, 0));
        assertFalse(FullOverdriveController.isDualKey("Controller (Flydigi Vader)", 0xffffL, 0));
        // What the robot saw on 2026-11-01: slot 0 an Xbox-style pad, slot 1 the DualKey, both nameless.
        assertFalse(FullOverdriveController.isDualKey("", 0x3ffL, 1));
        assertTrue(FullOverdriveController.isDualKey("", 0xffffL, 0));
    }

    @Test
    void aContactBounceTurnsNothingOn() {
        pad = true;
        run(FullOverdrive.HOLD_TO_ARM_S / 2);
        pad = false;
        run(1.0);
        assertFalse(defend);
        assertEquals(0, defendOnCalls);
        assertEquals(1.0, c.speedScale(), 0.0);
    }

    @Test
    void theDashboardRequestIsConsumedAndArmsOnce() {
        request = true;
        run(DT * 2);
        assertTrue(defend);
        assertFalse(request, "cleared so it cannot queue");
        assertEquals(1, defendOnCalls);
    }

    @Test
    void aRequestWhileDisabledDoesNotWaitForTheEnable() {
        teleop = false;
        request = true;
        run(DT * 2);
        assertFalse(request, "cleared even though it was refused");
        teleop = true;
        run(1.0);
        assertFalse(defend);
    }

    @Test
    void theDriverTurningDefendOffCancelsItAndDoesNotBlipItBackOn() {
        request = true;
        run(1.0);
        assertTrue(defend);
        defend = false;
        run(1.0);
        assertFalse(defend);
        assertFalse(c.ownsDefend());
        assertEquals(EndReason.DRIVER_CANCEL, c.core().endReason());
        assertEquals(1, defendOnCalls);
    }

    @Test
    void itNeverTurnsOffADefendTheDriverSet() {
        defend = true;
        request = true;
        run(1.0);
        assertTrue(defend);
        assertFalse(c.ownsDefend());
        assertEquals(0, defendOnCalls);
        assertEquals(0, defendOffCalls);
    }

    @Test
    void disablingTurnsDefendOffAndTheNextEnableStartsFresh() {
        request = true;
        run(1.0);
        assertTrue(defend);
        teleop = false;
        run(0.1);
        assertFalse(defend);
        assertEquals(EndReason.DISABLED, c.core().endReason());
        teleop = true;
        request = true;
        run(DT * 2);
        assertTrue(defend, "no cooldown carried over an enable");
    }

    @Test
    void aBrownoutWarningTurnsDefendOffAtOnce() {
        request = true;
        run(1.0);
        assertTrue(defend);
        risk = true;
        run(DT * 2);
        assertFalse(defend);
        assertEquals(EndReason.BROWNOUT_RISK, c.core().endReason());
    }

    @Test
    void aTiredBatteryNeverTurnsItOn() {
        volts = 11.0;
        request = true;
        run(1.0);
        assertFalse(defend);
        assertEquals(0, defendOnCalls);
    }
}
