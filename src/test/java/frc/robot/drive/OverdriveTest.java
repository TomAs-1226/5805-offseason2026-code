package frc.robot.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class OverdriveTest {

    /** X60 at 5800 rpm with FOC, 5.89:1, a 4 in wheel: 5800 / 60 / 5.8909 * pi * 0.1016 = 5.237 m/s. */
    private static final double TOP = 5800.0 / 60.0 / 5.8909 * Math.PI * 0.1016;

    @Test
    void heldInTeleopItLiftsTheCapToTheTopSpeed() {
        Overdrive o = new Overdrive(TOP);
        assertEquals(Overdrive.NORMAL_SPEED_MPS, o.speedCapMps(), 0.0);
        assertTrue(o.update(true, true, false, false));
        assertEquals(TOP, o.speedCapMps(), 1e-12);
        assertFalse(o.update(false, true, false, false), "let go");
        assertEquals(Overdrive.NORMAL_SPEED_MPS, o.speedCapMps(), 0.0);
    }

    @Test
    void neverWhileShootingNorOutsideTeleop() {
        Overdrive o = new Overdrive(TOP);
        assertFalse(o.update(true, true, true, false), "a shot's own cap rules");
        assertFalse(o.update(true, false, false, false), "autonomous or disabled");
        assertTrue(o.update(true, true, false, false), "the shot is over: back on, the button still held");
    }

    @Test
    void aBrownoutWarningDropsItUntilTheButtonIsLetGo() {
        Overdrive o = new Overdrive(TOP);
        assertTrue(o.update(true, true, false, false));
        assertFalse(o.update(true, true, false, true), "the battery could not carry it");
        assertFalse(o.update(true, true, false, false), "still held after the warning: stays out");
        o.update(false, true, false, false);
        assertTrue(o.update(true, true, false, false), "pressed again");
    }

    @Test
    void aTopSpeedBelowTheNormalCapIsNeverExceeded() {
        Overdrive o = new Overdrive(4.0);
        assertEquals(4.0, o.speedCapMps(), 0.0);
        o.update(true, true, false, false);
        assertEquals(4.0, o.speedCapMps(), 0.0);
        assertEquals(Overdrive.NORMAL_SPEED_MPS, new Overdrive(Double.NaN).speedCapMps(), 0.0, "no top speed known");
    }
}
