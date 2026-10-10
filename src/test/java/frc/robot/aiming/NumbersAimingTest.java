package frc.robot.aiming;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.managers.RobotManagerState;
import org.junit.jupiter.api.Test;

class NumbersAimingTest {

    private static final double[][] WHEELS = {{0.2794, 0.2985}, {0.2794, -0.2985}, {-0.2794, 0.2985}, {-0.2794, -0.2985}};

    private static NumbersAiming aiming() {
        ShotAim aim = new ShotAim(new AimDriveShaper(new AimDriveShaper.Config(), WHEELS));
        aim.setExitBehindM(0.0);
        return new NumbersAiming(aim, new AimedDrive());
    }

    @Test
    void lostPoseStopsAutomaticTurningAndRecoversDuringTheSameHeldPrepare() {
        NumbersAiming a = aiming();
        boolean[] usable = {true};
        a.setPoseUsable(() -> usable[0]);
        a.update(0, RobotManagerState.PREPARE_SCORE, false, 2, 4, 0, 0, 0, 0, 0);
        assertTrue(a.shotAim().active());
        usable[0] = false;
        a.update(.02, RobotManagerState.PREPARE_SCORE, false, 2, 4, 0, 0, 0, 0, 0);
        assertFalse(a.shotAim().active(), "do not turn toward an invalid field target");
        usable[0] = true;
        a.update(.04, RobotManagerState.PREPARE_SCORE, false, 2, 4, 0, 0, 0, 0, 0);
        assertTrue(a.shotAim().active(), "same prepare request resumes with a valid pose");
    }

    /** A field where everything is in the alliance zone except x > 12, the trench is x < 1 and the feed spot is (3, 1). */
    private static final NumbersAiming.Field FIELD = new NumbersAiming.Field() {
        @Override public boolean inAllianceZone(double x, double y) { return x <= 12; }
        @Override public boolean feedPathClear(double x, double y) { return y > 0.5; }
        @Override public boolean nearTrench(double x, double y) { return x < 1; }
        @Override public double[] feedTarget(double x, double y) { return new double[] {3.0, 1.0}; }
    };

    @Test
    void itAimsThroughTheScoringAndFeedingStatesAndNotTheFallbackOrForcedShots() {
        for (RobotManagerState s : new RobotManagerState[] {RobotManagerState.WARMUP_SCORE, RobotManagerState.PREPARE_SCORE,
                RobotManagerState.SCORE}) {
            assertEquals(ShotAim.Mode.SCORE, NumbersAiming.modeFor(s), s.name());
        }
        for (RobotManagerState s : new RobotManagerState[] {RobotManagerState.WARMUP_FEED, RobotManagerState.PREPARE_FEED,
                RobotManagerState.FEED}) {
            assertEquals(ShotAim.Mode.FEED, NumbersAiming.modeFor(s), s.name());
        }
        for (RobotManagerState s : new RobotManagerState[] {RobotManagerState.IDLE, RobotManagerState.FALLBACK_SCORE,
                RobotManagerState.FALLBACK_FEED, RobotManagerState.FORCE_SCORE, RobotManagerState.UNJAM}) {
            assertNull(NumbersAiming.modeFor(s), s.name());
        }
    }

    @Test
    void scoringOnRedPutsTheBackToTheRedHub() {
        NumbersAiming a = aiming();
        // Three metres east of the red hub: the back faces west to it, so the front faces east, 0 rad.
        double x = NumbersAiming.RED_HUB[0] + 3.0;
        for (int i = 0; i < 50; i++) {
            a.update(i * 0.02, RobotManagerState.SCORE, true, x, NumbersAiming.RED_HUB[1], 0.0, 0.0, 0.0, 0.0, 0.0);
        }
        assertTrue(a.shotAim().active());
        assertEquals(0.0, a.shotAim().robotDirectionRad(), 1e-6);
        assertEquals(3.0, a.distanceM(), 1e-6);
        assertTrue(a.atGoal(0.25));
    }

    @Test
    void feedingWaitsForTheFieldAndThenAimsAtItsFeedLocation() {
        NumbersAiming a = aiming();
        a.update(0.0, RobotManagerState.FEED, false, 8.0, 4.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        assertFalse(a.shotAim().active(), "no FieldUtil, no feed location: no aim");
        assertTrue(a.inAllianceZone() && a.inSafeFeedingLocation() && !a.nearTrench(), "the placeholders' answers");
        a.setField(FIELD);
        a.update(0.02, RobotManagerState.FEED, false, 8.0, 4.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        assertTrue(a.shotAim().active());
        assertEquals(ShotAim.Mode.FEED, a.shotAim().mode());
        // (8, 4) to the feed spot (3, 1): hypot(5, 3).
        assertEquals(Math.hypot(5.0, 3.0), a.distanceM(), 1e-6);
    }

    @Test
    void leavingTheShootingStatesStopsTheAim() {
        NumbersAiming a = aiming();
        a.update(0.0, RobotManagerState.SCORE, false, 8.0, 4.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        assertTrue(a.shotAim().active());
        a.update(0.02, RobotManagerState.IDLE, false, 8.0, 4.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        assertFalse(a.shotAim().active());
        assertTrue(Double.isNaN(a.distanceM()));
        assertTrue(a.atGoal(0.25), "a fallback or forced shot has no aim to wait for");
    }

    @Test
    void theFieldAnswersComeFromTheFieldAtTheRobotsPosition() {
        NumbersAiming a = aiming();
        a.setField(FIELD);
        a.update(0.0, RobotManagerState.IDLE, false, 13.0, 0.2, 0.0, 0.0, 0.0, 0.0, 0.5);
        assertFalse(a.inAllianceZone());
        assertFalse(a.inSafeFeedingLocation());
        assertFalse(a.nearTrench());
        assertTrue(a.isMoving());
        a.update(0.02, RobotManagerState.IDLE, false, 0.5, 2.0, 0.0, 0.0, 0.0, 0.0, 0.1);
        assertTrue(a.inAllianceZone() && a.inSafeFeedingLocation() && a.nearTrench());
        assertFalse(a.isMoving());
    }
}
