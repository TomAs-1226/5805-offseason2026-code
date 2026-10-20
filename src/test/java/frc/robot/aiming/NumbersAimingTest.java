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
    void productionSensorFrameIdentityReachesStillnessWithoutCountingRepeatedControllerTicks() {
        NumbersAiming a = aiming();
        double x = NumbersAiming.BLUE_HUB[0] + 3, y = NumbersAiming.BLUE_HUB[1];
        for (int i = 0; i < 50; i++) {
            a.updateMeasuredMotion(i * .02, RobotManagerState.PREPARE_SCORE, false,
                    x, y, 0, 0, 0, 0, 0, 0, 100);
            assertFalse(a.shotAim().tracker().measuredZeroMotionConfirmed(),
                    "all three layers must preserve a single cached native sensor frame");
        }
        for (int i = 1; i <= 25; i++)
            a.updateMeasuredMotion(1 + i * .02, RobotManagerState.PREPARE_SCORE, false,
                    x, y, 0, 0, 0, 0, 0, 0, 100 + i * .02);
        assertTrue(a.shotAim().tracker().measuredZeroMotionConfirmed());
        a.shotAim().tracker().measurementBasisChanged();
        assertFalse(a.shotAim().tracker().measuredZeroMotionConfirmed());
    }

    @Test
    void measuredRobotVelocityUsesFieldHeadingWithoutAnExtraAllianceFlip() {
        double flight = ShotAim.effectiveTimeOfFlight(1.2);
        for (boolean red : new boolean[] {false, true}) {
            NumbersAiming a = aiming();
            a.setTimeOfFlightTables(d -> 1.2, d -> 1.2);
            double[] hub = red ? NumbersAiming.RED_HUB : NumbersAiming.BLUE_HUB;
            double heading = red ? Math.PI : 0;
            double sign = red ? -1 : 1;
            double x = hub[0] + sign * 3;
            // Actual robot travels backward/left; commands travel oppositely. Its actual field
            // velocity is (-.5,.3) on Blue, (+.5,-.3) on Red, independent of operator perspective.
            a.updateMeasuredMotion(0, RobotManagerState.PREPARE_SCORE, red, x, hub[1], heading, 0,
                    sign * .5, -sign * .3, -.5, .3);
            HeadingTracker.Aim solved = a.shotAim().tracker().aim();
            assertEquals(hub[0] + sign * .5 * flight, solved.aimX(), 1e-12);
            assertEquals(hub[1] - sign * .3 * flight, solved.aimY(), 1e-12);
            assertEquals(Math.hypot(3 - .5 * flight, .3 * flight), a.scoringDistanceM(), 1e-12);
            assertEquals(Math.hypot(.5, .3) > ShotAim.MOVING_MPS, a.isMoving());
        }
    }

    @Test
    void quarterTurnMotionLeadsInTheMeasuredFieldDirectionOnBothAlliances() {
        double flight = ShotAim.effectiveTimeOfFlight(1.2);
        for (boolean red : new boolean[] {false, true}) {
            NumbersAiming a = aiming();
            a.setTimeOfFlightTables(d -> 1.2, d -> 1.2);
            double[] hub = red ? NumbersAiming.RED_HUB : NumbersAiming.BLUE_HUB;
            double sign = red ? -1 : 1;
            // At +90 degrees, robot-forward is field north and robot-left is field west.
            // Red's +270-degree heading reverses both, independently of stick perspective.
            a.updateMeasuredMotion(0, RobotManagerState.PREPARE_SCORE, red,
                    hub[0] + sign * 3, hub[1], red ? 3 * Math.PI / 2 : Math.PI / 2, 0,
                    sign * .3, sign * .5, -.5, .3);
            HeadingTracker.Aim solved = a.shotAim().tracker().aim();
            assertTrue(solved.converged());
            // Add the actual inherited field motion back to the virtual goal: the ball lands
            // at the hub, even though the driver is asking for motion in the opposite direction.
            assertEquals(hub[0], solved.aimX() - sign * .3 * flight, 1e-12);
            assertEquals(hub[1], solved.aimY() - sign * .5 * flight, 1e-12);
        }
    }

    @Test
    void measuredStationaryShotsRetainTheHubRangeAndRearFacingOnBothAlliances() {
        for (boolean red : new boolean[] {false, true}) {
            NumbersAiming a = aiming();
            a.setTimeOfFlightTables(d -> 1.2, d -> 1.2);
            double[] hub = red ? NumbersAiming.RED_HUB : NumbersAiming.BLUE_HUB;
            double heading = red ? Math.PI : 0;
            double x = hub[0] + (red ? -3 : 3);
            for (int i = 0; i < 50; i++) {
                a.updateMeasuredMotion(i * .02, RobotManagerState.PREPARE_SCORE, red, x, hub[1],
                        heading, 0, 0, 0, 0, 0);
            }
            assertEquals(3, a.scoringDistanceM(), 1e-12);
            assertEquals(0, HeadingTracker.wrap(a.shotAim().robotDirectionRad() - heading), 1e-9);
            assertTrue(a.atGoal(.15));
            assertFalse(a.isMoving());
        }
    }

    @Test
    void invalidMeasuredMotionClearsPublishedReadinessAndRecoversOnTheNextValidSample() {
        NumbersAiming a = aiming();
        a.setTimeOfFlightTables(d -> 1.2, d -> 1.2);
        double x = NumbersAiming.BLUE_HUB[0] + 3;
        double y = NumbersAiming.BLUE_HUB[1];
        var nt = org.wpilib.networktables.NetworkTableInstance.getDefault();
        try (var ready = nt.getBooleanTopic("/Catalyst/Aim/Ready").subscribe(false);
                var state = nt.getStringTopic("/Catalyst/Aim/State").subscribe("");
                var mode = nt.getStringTopic("/Catalyst/Aim/Mode").subscribe("");
                var cap = nt.getDoubleTopic("/Catalyst/Aim/SpeedCapMps").subscribe(0)) {
            for (int i = 0; i < 50; i++) {
                a.updateMeasuredMotion(i * .02, RobotManagerState.PREPARE_SCORE, false,
                        x, y, 0, 0, 0, 0, 0, 0);
            }
            assertTrue(ready.get());
            assertEquals("ALIGNED", state.get());
            a.updateMeasuredMotion(1, RobotManagerState.PREPARE_SCORE, false,
                    x, y, 0, 0, 0, 0, Double.NaN, 0);
            assertFalse(a.atGoal(.15));
            assertFalse(ready.get(), "Console must not retain the previous sample's ready answer");
            assertEquals("IDLE", state.get());
            assertEquals("stick", mode.get());
            assertTrue(Double.isNaN(cap.get()));
            a.updateMeasuredMotion(1.02, RobotManagerState.PREPARE_SCORE, false,
                    x, y, 0, 0, 0, 0, 0, 0);
            assertTrue(a.atGoal(.15));
            assertTrue(ready.get());
            assertEquals("ALIGNED", state.get());
            assertEquals("V8", mode.get());
        }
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
