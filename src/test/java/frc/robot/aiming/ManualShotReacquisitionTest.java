package frc.robot.aiming;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

class ManualShotReacquisitionTest {
    @Test void ordinaryHeldShotKeepsItsExistingOdometryCarryWithoutANewFrame() {
        var gate = new ManualShotReacquisition();
        gate.update(10, true, true, false, 4, false);
        assertFalse(gate.turning());
        assertFalse(gate.needsFix());
    }

    @Test void overrideRequiresFreshAgreeingCaptureAfterTheLastTurnAndThenAllowsCarryAgain() {
        var gate = new ManualShotReacquisition();
        gate.update(10, true, true, true, 9.99, true);
        gate.update(10.02, true, true, true, 10.01, true);
        assertTrue(gate.turning());
        assertTrue(gate.needsFix(), "a fix during continued turning cannot satisfy reacquisition");
        gate.update(10.03, true, true, false, 10.02, true);
        assertFalse(gate.turning());
        assertTrue(gate.needsFix(), "capture must be strictly newer than the final turn loop");
        gate.update(10.04, true, true, false, 10.035, false);
        assertTrue(gate.needsFix(), "unusable/disagreeing accepted poses cannot authorize feed");
        gate.update(10.05, true, true, false, 10.045, true);
        assertFalse(gate.needsFix());
        gate.update(13, true, true, false, 10.045, false);
        assertFalse(gate.needsFix(), "after reacquisition the existing localization carry controls feed");
    }

    @Test void staleFutureMissingAndNonfiniteFramesCannotReleaseTheLatch() {
        var gate = new ManualShotReacquisition();
        gate.update(1, true, true, true, 0, false);
        for (double capture : new double[] {1, 1.1, 2.01, Double.NaN, Double.POSITIVE_INFINITY}) {
            gate.update(2, true, true, false, capture, true);
            assertTrue(gate.needsFix());
        }
        gate.update(2, true, true, false, 1.9, true);
        assertFalse(gate.needsFix());
    }

    @Test void releaseStopsYawOverrideButRepressCannotBypassTheNeededFrame() {
        var gate = new ManualShotReacquisition();
        gate.update(1, true, true, true, .9, true);
        gate.update(1.01, true, false, true, .9, true);
        assertFalse(gate.turning());
        assertTrue(gate.needsFix());
        gate.update(1.02, true, true, false, .9, true);
        assertTrue(gate.needsFix());
        gate.update(1.04, true, false, false, 1.03, true);
        assertFalse(gate.needsFix(), "a real post-turn fix while RT is released is still evidence");
    }

    @Test void forceShuttleAndAutoDoNotArmTheNormalTeleopGuardAndModeExitClearsIt() {
        var gate = new ManualShotReacquisition();
        gate.update(1, true, false, true, Double.NaN, false);
        assertFalse(gate.turning());
        assertFalse(gate.needsFix());
        gate.update(2, true, true, true, Double.NaN, false);
        gate.update(3, false, true, true, Double.NaN, false);
        assertFalse(gate.turning());
        assertFalse(gate.needsFix());
    }

    @Test void releaseWhileStillYawingCannotCountAnInTurnFrameAsPostTurnEvidence() {
        var gate = new ManualShotReacquisition();
        gate.update(1, true, true, true, .99, true);
        gate.update(1.02, true, false, true, 1.01, true);
        assertFalse(gate.turning(), "released RT no longer owns a shooting override");
        assertTrue(gate.needsFix(), "continued yaw cannot clear a previously armed requirement");
        gate.update(1.04, true, false, true, 1.035, true);
        gate.update(1.05, true, true, false, 1.035, true);
        assertTrue(gate.needsFix(), "center plus RT repress needs a capture after the final yaw loop");
        gate.update(1.06, true, true, false, 1.055, true);
        assertFalse(gate.needsFix());
    }
}
