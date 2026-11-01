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
    void aHeldKeyTurnsDefendOnForFifteenSecondsThenOff() {
        pad = true;
        run(FullOverdrive.HOLD_TO_ARM_S + 0.1);
        assertTrue(defend);
        assertTrue(c.ownsDefend());
        pad = false;
        run(FullOverdrive.DURATION_S - 1.0);
        assertTrue(defend);
        run(2.0);
        assertFalse(defend);
        assertEquals(EndReason.TIMEOUT, c.core().endReason());
        assertEquals(1, defendOnCalls);
        assertEquals(1, defendOffCalls);
    }

    @Test
    void aTapTurnsNothingOn() {
        pad = true;
        run(0.1);
        pad = false;
        run(1.0);
        assertFalse(defend);
        assertEquals(0, defendOnCalls);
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
