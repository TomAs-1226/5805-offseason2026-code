package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

class AutoShotYawHandoffTest {
    @Test void anUnacquiredAimRetainsAuthoredYawOnEitherTurnDirection() {
        for (double turn : new double[] {-1.2, 1.2}) {
            var handoff = new AutoShotYawHandoff();
            assertEquals(turn, handoff.fallbackTurn(turn, false, false));
            assertEquals(turn, handoff.fallbackTurn(turn, true, false),
                    "reaching the clear shooting region is not a validated aim acquisition");
            assertEquals(turn, handoff.fallbackTurn(turn, true, false));
        }
    }

    @Test void onlyARealAimAcquisitionSuppressesCoarseYawDuringItsLaterLoss() {
        var handoff = new AutoShotYawHandoff();
        handoff.fallbackTurn(1, true, true);
        assertEquals(0, handoff.fallbackTurn(-1, true, false),
                "a short loss must not jerk back from a validated led shot to the coarse path");
        assertEquals(-1, handoff.fallbackTurn(-1, false, false),
                "physical crossing/path yaw regains ownership outside the clear shooting region");
        assertEquals(-1, handoff.fallbackTurn(-1, true, false));
        handoff.fallbackTurn(1, true, true);
        handoff.reset();
        assertEquals(1, handoff.fallbackTurn(1, true, false), "a new leg needs its own first acquisition");
    }
}
