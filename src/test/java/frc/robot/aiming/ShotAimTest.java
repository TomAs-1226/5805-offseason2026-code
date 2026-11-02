package frc.robot.aiming;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/** Numbers' shot aim: 581's shot model for this robot on V8's heading control. */
class ShotAimTest {

    @Test void independentHeldHubCapSurvivesStoppedAimAndReleasesThroughExistingLimiter() {
        ShotAim a=aim();
        boolean[] held={true}; double[] scale={1};
        a.setTranslationCap(()->held[0]?ShotAim.SCORE_SPEED_CAP_MPS*scale[0]:Double.POSITIVE_INFINITY);
        assertFalse(a.active());
        assertEquals(.75,a.capMps(),1e-12);
        assertEquals(.75,Math.hypot(a.limitTranslation(3,4)[0],a.limitTranslation(3,4)[1]),1e-12);
        a.start(ShotAim.Mode.SCORE,0);a.stop();
        assertEquals(.75,a.capMps(),1e-12,"pose loss stopping aim cannot remove a held drive cap");
        scale[0]=.70;
        assertEquals(.525,a.capMps(),1e-12);
        var limiter=new frc.lib.catalyst.autonomy.VelocityLimiter();
        limiter.reset(4,0);
        var capped=frc.robot.drive.DriverVelocity.limit(limiter,.02,4,0,2,2,a.capMps());
        assertEquals(.525,capped[0],1e-12);
        held[0]=false;
        assertEquals(Double.POSITIVE_INFINITY,a.capMps());
        var released=frc.robot.drive.DriverVelocity.limit(limiter,.02,4,0,2,2,a.capMps());
        assertTrue(released[0]>.525 && released[0]<=.565+1e-12,"release keeps the existing acceleration ramp");
    }

    @Test void invalidIndependentCapFailsClosedInsteadOfUncappingOrThrowing() {
        ShotAim a=aim();
        for(double invalid:new double[]{Double.NaN,Double.NEGATIVE_INFINITY,-1}) {
            a.setTranslationCap(()->invalid);
            assertEquals(0,a.capMps(),0);
            assertEquals(0,Math.hypot(a.limitTranslation(3,4)[0],a.limitTranslation(3,4)[1]),0);
        }
        a.setTranslationCap(()->{throw new IllegalStateException("test failure");});
        assertEquals(0,a.capMps(),0);
    }

    @Test void newlyHeldCapBoundsTheCachedNativeVelocityBeforeTheNextAimUpdate() {
        ShotAim a=aim();
        double[] heldCap={Double.POSITIVE_INFINITY};
        a.setTranslationCap(()->heldCap[0]);
        a.start(ShotAim.Mode.FEED,0);
        for(int i=0;i<60;i++) a.updateMeasuredMotion(i*.02,HUB_X+3,HUB_Y,0,0,
                -5,0,0,0,HUB_X,HUB_Y);
        assertEquals(4,Math.hypot(a.velocity()[0],a.velocity()[1]),1e-12);
        heldCap[0]=ShotAim.SCORE_SPEED_CAP_MPS;
        double[] request=a.velocity();
        assertEquals(.75,Math.hypot(request[0],request[1]),1e-12,
                "AimedDrive reads this cached command directly between aim updates");
        assertTrue(request[0]<0,"the boundary cap preserves driver direction");
    }

    private static final double HUB_X = 10.0;
    private static final double HUB_Y = 4.0;
    /** Numbers' wheel positions for the tests, m: 581's practice-bot constants, which Numbers' placeholders hold. */
    private static final double[][] WHEELS = {{0.2794, 0.2985}, {0.2794, -0.2985}, {-0.2794, 0.2985}, {-0.2794, -0.2985}};

    private static ShotAim aim() {
        return new ShotAim(new AimDriveShaper(new AimDriveShaper.Config(), WHEELS));
    }

    private static ShotAim measuredAim() {
        ShotAim a = aim();
        a.setExitBehindM(0.0);
        a.setTimeOfFlight(d -> 1.2);
        a.start(ShotAim.Mode.SCORE, 0.0);
        return a;
    }

    @Test
    void stalledRobotGetsNoBallisticLeadEvenWithAFullDriveCommand() {
        ShotAim a = measuredAim();
        for (int i = 0; i < 60; i++) {
            a.updateMeasuredMotion(i * .02, HUB_X + 3, HUB_Y, 0, 0, -4, 0, 0, 0, HUB_X, HUB_Y);
        }
        assertEquals(HUB_X, a.tracker().aim().aimX(), 1e-12);
        assertEquals(HUB_Y, a.tracker().aim().aimY(), 1e-12);
        assertEquals(3, a.distanceM(), 1e-12);
        assertEquals(.75, Math.hypot(a.velocity()[0], a.velocity()[1]), 1e-9,
                "drive shaping still caps the command independently of actual stalled motion");
    }

    @Test
    void brakingMomentumStillLeadsTheShotWhenTheDriveCommandIsZero() {
        ShotAim a = measuredAim();
        a.updateMeasuredMotion(0, HUB_X + 3, HUB_Y, 0, 0, 0, 0, -.5, .3, HUB_X, HUB_Y);
        double flight = ShotAim.effectiveTimeOfFlight(1.2);
        assertEquals(HUB_X + .5 * flight, a.tracker().aim().aimX(), 1e-12);
        assertEquals(HUB_Y - .3 * flight, a.tracker().aim().aimY(), 1e-12);
        assertEquals(0, Math.hypot(a.velocity()[0], a.velocity()[1]), 1e-12);
    }

    @Test
    void ballisticLeadFollowsMeasuredDirectionThroughACommandReversal() {
        ShotAim a = measuredAim();
        // Driver asks to reverse east, while the robot is still moving west. Do not lead east.
        a.updateMeasuredMotion(0, HUB_X + 3, HUB_Y, 0, 0, .5, 0, -.5, 0, HUB_X, HUB_Y);
        double flight = ShotAim.effectiveTimeOfFlight(1.2);
        assertEquals(HUB_X + .5 * flight, a.tracker().aim().aimX(), 1e-12);
        // Measured motion reverses next loop; neither delivery learning nor the command filter
        // may carry the old ballistic direction through this observation.
        a.updateMeasuredMotion(.02, HUB_X + 3, HUB_Y, 0, 0, -.5, 0, .5, 0, HUB_X, HUB_Y);
        assertEquals(HUB_X - .5 * flight, a.tracker().aim().aimX(), 1e-12);
    }

    @Test
    void governorUsesTheLiveYawBudgetAndTracksItsReductionAndRestore() {
        ShotAim a = measuredAim();
        a.start(ShotAim.Mode.FEED, 0);
        a.tracker().config().maxRateRadps(.5);
        a.updateMeasuredMotion(0, HUB_X + 3, HUB_Y, 0, 0, 0, 4, 0, 0, HUB_X, HUB_Y);
        assertEquals(.75 * .5 * 3, a.shaper().capTargetMps(), 1e-9,
                "bearing swing must fit the live yaw limit, not the constructor's3rad/s");
        a.tracker().config().maxRateRadps(.35);
        a.setDriverSpeedScale(.7);
        a.updateMeasuredMotion(.02, HUB_X + 3, HUB_Y, 0, 0, 0, 2.8, 0, 0, HUB_X, HUB_Y);
        assertEquals(.75 * .35 * 3, a.shaper().capTargetMps(), 1e-9);
        a.tracker().config().maxRateRadps(3.5);
        a.setDriverSpeedScale(1);
        a.updateMeasuredMotion(.04, HUB_X + 3, HUB_Y, 0, 0, 0, 4, 0, 0, HUB_X, HUB_Y);
        assertTrue(a.shaper().capTargetMps() > 4, "releasing the reduced yaw budget restores headroom");
    }

    @Test
    void missingMeasuredMotionRejectsReadinessAndFacingUntilTheNextValidObservation() {
        ShotAim a = measuredAim();
        a.updateMeasuredMotion(0, HUB_X + 3, HUB_Y, 0, 0, 0, 0, 0, 0, HUB_X, HUB_Y);
        assertTrue(a.atGoal(.15));
        a.updateMeasuredMotion(.02, HUB_X + 3, HUB_Y, 0, 0, 0, 0, Double.NaN, 0, HUB_X, HUB_Y);
        assertFalse(a.atGoal(.15));
        assertTrue(Double.isNaN(a.robotDirectionRad()));
        a.updateMeasuredMotion(.04, HUB_X + 3, HUB_Y, 0, Double.NaN, 0, 0, 0, 0, HUB_X, HUB_Y);
        assertFalse(a.atGoal(.15), "missing angular motion must not assume a stationary offset exit");
        a.updateMeasuredMotion(.06, HUB_X + 3, HUB_Y, 0, 0, 0, 0, 0, 0, HUB_X, HUB_Y);
        assertTrue(a.atGoal(.15));
        assertTrue(Double.isFinite(a.robotDirectionRad()));
    }

    /** Standing {@code loops} loops at (x, y) with the robot's front at {@code heading}, the driver still. */
    private static void stand(ShotAim a, double x, double y, double heading, int loops) {
        for (int i = 0; i < loops; i++) {
            a.update(i * 0.02, x, y, heading, 0.0, 0.0, 0.0, HUB_X, HUB_Y);
        }
    }

    @Test
    void theShooterFacesBackwardSoTheRobotsFrontPointsAwayFromTheHub() {
        ShotAim a = aim();
        a.setExitBehindM(0.0);
        a.start(ShotAim.Mode.SCORE, 0.0);
        // Three metres east of the hub, the hub due west: the back faces west, so the front faces east, 0 rad.
        stand(a, HUB_X + 3.0, HUB_Y, 0.0, 50);
        assertEquals(0.0, a.robotDirectionRad(), 1e-6);
        // Due south of it, the front faces south (-pi/2) so the back faces the hub to the north.
        ShotAim b = aim();
        b.setExitBehindM(0.0);
        b.start(ShotAim.Mode.SCORE, 0.0);
        stand(b, HUB_X, HUB_Y - 3.0, -Math.PI / 2, 50);
        assertEquals(-Math.PI / 2, b.robotDirectionRad(), 1e-6);
    }

    @Test
    void theEffectiveTimeOfFlightIs581sDragDecay() {
        // (1 - e^(-0.465 * 1.2)) / 0.465 = (1 - e^(-0.558)) / 0.465 = (1 - 0.572353) / 0.465 = 0.919672
        assertEquals(0.919672, ShotAim.effectiveTimeOfFlight(1.2), 1e-6);
        // A short flight keeps almost all of it: the first-order term is t itself.
        assertEquals(0.01, ShotAim.effectiveTimeOfFlight(0.01), 3e-5);
        assertEquals(0.0, ShotAim.effectiveTimeOfFlight(0.0), 0.0);
        assertEquals(0.0, ShotAim.effectiveTimeOfFlight(Double.NaN), 0.0);
    }

    @Test
    void scoringEasesTheDriverDownToHalfTheOriginalCapAtTenMetresPerSecondSquared() {
        ShotAim a = aim();
        a.start(ShotAim.Mode.SCORE, 0.0);
        // Driving straight at the hub at 4 m/s: closing on it swings nothing, so only the mode's cap acts.
        double x = HUB_X + 4.0;
        double firstLoop = 0;
        for (int i = 0; i < 40; i++) {
            a.update(i * 0.02, x, HUB_Y, 0.0, 0.0, -4.0, 0.0, HUB_X, HUB_Y);
            double speed = Math.hypot(a.velocity()[0], a.velocity()[1]);
            if (i == 1) {
                firstLoop = speed;
            }
            x -= speed * 0.02;
        }
        // The cap starts at the top speed (5.24) and falls 0.2 m/s a loop: after the second loop it is 4.84, above
        // the 4 m/s asked, so the driver still has all of it.
        assertEquals(4.0, firstLoop, 1e-9);
        // (5.24 - 0.75) / 10 = 0.449 s: by 0.8 s the cap is 0.75.
        assertEquals(ShotAim.SCORE_SPEED_CAP_MPS, Math.hypot(a.velocity()[0], a.velocity()[1]), 1e-9);
        assertEquals(ShotAim.SCORE_SPEED_CAP_MPS, a.capMps(), 1e-9);
    }

    @Test
    void bothMovingShotModesLimitHeadingOverrideTranslationAndReleaseItWhenStopped() {
        for (ShotAim.Mode mode : ShotAim.Mode.values()) {
            ShotAim a = aim();
            a.start(mode, 0.0);
            stand(a, HUB_X + 3.0, HUB_Y, 0.0, 60);
            double expectedCap = mode == ShotAim.Mode.SCORE ? 0.75 : 4.0;
            assertEquals(expectedCap, a.capMps(), 1e-9);
            double[] v = a.limitTranslation(3.0, -4.0);
            assertEquals(expectedCap, Math.hypot(v[0], v[1]), 1e-9);
            assertEquals(-0.75, v[0] / v[1], 1e-9, "the requested direction is preserved");
            double[] slow = a.limitTranslation(0.1, -0.2);
            assertEquals(0.1, slow[0], 1e-9);
            assertEquals(-0.2, slow[1], 1e-9);
            a.stop();
            double[] released = a.limitTranslation(3.0, -4.0);
            assertEquals(3.0, released[0], 1e-9);
            assertEquals(-4.0, released[1], 1e-9);
        }
    }

    @Test
    void driverSpeedScaleImmediatelyCapsHeadingOverrideAndSafeSpeedForEitherShotMode() {
        for (ShotAim.Mode mode : ShotAim.Mode.values()) {
            ShotAim a = aim();
            a.start(mode, 0);
            stand(a, HUB_X + 3, HUB_Y, 0, 60);
            double base = mode == ShotAim.Mode.SCORE ? .75 : 4;
            a.setDriverSpeedScale(.7);
            assertEquals(base * .7, a.capMps(), 1e-12);
            double[] manual = a.limitTranslation(3, -4);
            assertEquals(base * .7, Math.hypot(manual[0], manual[1]), 1e-12);
            assertEquals(-.75, manual[0] / manual[1], 1e-12);
            assertTrue(a.movingBeyondSafeSpeed(base * .7 + .06));
            assertFalse(a.movingBeyondSafeSpeed(base * .7));
            a.setDriverSpeedScale(1);
            assertEquals(base, a.capMps(), 1e-12, "release restores the unmodified base cap");
            a.stop();
            assertEquals(Double.POSITIVE_INFINITY, a.capMps());
        }
    }

    @Test
    void driverSpeedScaleIsBoundedAndCannotDoubleScaleRequestsOrMeasuredBallistics() {
        ShotAim a = measuredAim();
        stand(a, HUB_X + 3, HUB_Y, 0, 60);
        a.setDriverSpeedScale(0);
        assertEquals(.15, a.capMps(), 1e-12);
        a.setDriverSpeedScale(-2);
        assertEquals(.15, a.capMps(), 1e-12);
        for (double invalid : new double[] {2, Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            a.setDriverSpeedScale(invalid);
            assertEquals(.75, a.capMps(), 1e-12);
        }
        a.setDriverSpeedScale(.7);
        for (int i = 60; i < 90; i++) {
            a.updateMeasuredMotion(i * .02, HUB_X + 3, HUB_Y, 0, 0,
                    -.4, 0, -.6, .2, HUB_X, HUB_Y);
        }
        assertEquals(-.4, a.velocity()[0], 1e-12, "the already scaled driver's request is not multiplied again");
        assertEquals(0, a.velocity()[1], 1e-12);
        double flight = ShotAim.effectiveTimeOfFlight(1.2);
        assertEquals(HUB_X + .6 * flight, a.tracker().aim().aimX(), 1e-12);
        assertEquals(HUB_Y - .2 * flight, a.tracker().aim().aimY(), 1e-12);
    }

    @Test
    void aRetainedGovernorVelocityCannotEscapeANewDriverSpeedCeiling() {
        ShotAim a = aim();
        a.shaper().config().accelLimitMps2(.1);
        a.start(ShotAim.Mode.FEED, 0);
        for (int i = 0; i < 60; i++) {
            a.updateMeasuredMotion(i * .02, HUB_X + 3, HUB_Y, 0, 0,
                    -5, 0, 0, 0, HUB_X, HUB_Y);
        }
        assertEquals(4, Math.hypot(a.velocity()[0], a.velocity()[1]), 1e-12);
        a.setDriverSpeedScale(.7);
        assertEquals(2.8, Math.hypot(a.velocity()[0], a.velocity()[1]), 1e-12,
                "the cached native request is capped before the next update");
        a.updateMeasuredMotion(1.2, HUB_X + 3, HUB_Y, 0, 0,
                -3.5, 0, 0, 0, HUB_X, HUB_Y);
        assertEquals(2.8, Math.hypot(a.velocity()[0], a.velocity()[1]), 1e-12);
    }

    @Test
    void theFirstThreeTenthsWithTheSticksMovingAreTheDriverStillDeciding() {
        ShotAim a = aim();
        a.start(ShotAim.Mode.FEED, 10.0);
        a.update(10.0, 5.0, 2.0, 0.0, 0.0, 1.0, 0.0, HUB_X, HUB_Y);
        assertTrue(a.driverStillDecidingSotm());
        a.update(10.25, 5.0, 2.0, 0.0, 0.0, 1.0, 0.0, HUB_X, HUB_Y);
        assertTrue(a.driverStillDecidingSotm(), "0.25 s in");
        a.update(10.35, 5.0, 2.0, 0.0, 0.0, 1.0, 0.0, HUB_X, HUB_Y);
        assertFalse(a.driverStillDecidingSotm(), "0.35 s in");
        ShotAim still = aim();
        still.start(ShotAim.Mode.FEED, 0.0);
        still.update(0.0, 5.0, 2.0, 0.0, 0.0, 0.0, 0.0, HUB_X, HUB_Y);
        assertFalse(still.driverStillDecidingSotm(), "sticks still: nothing to decide");
    }

    @Test
    void atGoalWhenTheBackFacesTheHubWithinTheGoalCentricTolerance() {
        ShotAim a = aim();
        a.setExitBehindM(0.0);
        a.start(ShotAim.Mode.SCORE, 0.0);
        stand(a, HUB_X + 3.0, HUB_Y, 0.0, 60);
        // 10 in at 3 m is atan2(0.254, 3) = 4.84 degrees either side.
        assertEquals(Math.atan2(0.254, 3.0), a.toleranceRad(), 1e-9);
        assertTrue(a.atGoal(0.25), "facing away from the hub, the back on it");
        ShotAim wrong = aim();
        wrong.setExitBehindM(0.0);
        wrong.start(ShotAim.Mode.SCORE, 0.0);
        // Front toward the hub: the shooter points the wrong way entirely, and holding still it will not get there.
        for (int i = 0; i < 5; i++) {
            wrong.update(i * 0.02, HUB_X + 3.0, HUB_Y, Math.PI, 0.0, 0.0, 0.0, HUB_X, HUB_Y);
        }
        assertFalse(wrong.atGoal(0.25));
    }

    @Test
    void theTablesAreReadAtTheDistanceFromTheCentreAs581MeasuredThem() {
        // The CAD's exit, 0.286 m behind the centre: aimed from 3 m, the ball leaves 2.714 m from the hub, but 581's
        // tables and tolerance are keyed by the centre's 3 m.
        ShotAim a = aim();
        double[] readAt = {Double.NaN};
        a.setTimeOfFlight(d -> {
            readAt[0] = d;
            return 1.2;
        });
        a.start(ShotAim.Mode.SCORE, 0.0);
        stand(a, HUB_X + 3.0, HUB_Y, 0.0, 60);
        assertEquals(3.0, a.distanceM(), 1e-9);
        assertEquals(3.0, readAt[0], 1e-9);
        assertEquals(Math.atan2(0.254, 3.0), a.toleranceRad(), 1e-9);
    }

    @Test
    void safeSpeedNearGoalAngleAndMovingAreThe581HooksAnswers() {
        ShotAim a = aim();
        a.start(ShotAim.Mode.SCORE, 0.0);
        stand(a, HUB_X + 3.0, HUB_Y, 0.0, 60);
        assertTrue(a.movingBeyondSafeSpeed(1.0), "1 m/s is past scoring's 0.75");
        assertFalse(a.movingBeyondSafeSpeed(0.5));
        assertTrue(a.nearGoalAngle(Math.toRadians(30), Math.toRadians(90)));
        assertFalse(a.nearGoalAngle(Math.toRadians(120), Math.toRadians(90)));
        assertTrue(ShotAim.isMoving(0.25));
        assertFalse(ShotAim.isMoving(0.1));
        a.stop();
        assertFalse(a.movingBeyondSafeSpeed(9.0), "not aiming, no cap");
        assertFalse(a.atGoal(0.25));
    }

    @Test
    void aLoopWithoutAPoseSendsTheDriversCappedVelocityAndNothingElse() {
        ShotAim a = aim();
        a.start(ShotAim.Mode.SCORE, 0.0);
        stand(a, HUB_X + 3.0, HUB_Y, 0.0, 10);
        a.update(0.3, Double.NaN, HUB_Y, 0.0, 0.0, 1.0, 0.0, HUB_X, HUB_Y);
        assertTrue(Double.isNaN(a.distanceM()));
        assertTrue(Double.isFinite(a.velocity()[0]) && Double.isFinite(a.velocity()[1]));
        a.update(0.32, HUB_X + 3.0, HUB_Y, 0.0, 0.0, 0.0, 0.0, HUB_X, HUB_Y);
        assertTrue(Double.isFinite(a.robotDirectionRad()) && Double.isFinite(a.feedforwardRadps()), "back on the next good loop");
    }

    @Test void measuredSpeedNoiseAtTheCommandCapDoesNotChatterTheFeedGate() {
        ShotAim a=aim();a.start(ShotAim.Mode.SCORE,0);
        stand(a,HUB_X+3,HUB_Y,0,60);
        assertEquals(.75,a.capMps(),1e-9,"operator's commanded cap is unchanged");
        for(int i=0;i<20;i++) for(double speed:new double[]{.749,.755,.761,.747,.768,.752})
            assertFalse(a.movingBeyondSafeSpeed(speed),"ordinary feedback ripple at capped speed");
        assertTrue(a.movingBeyondSafeSpeed(.82),"material overspeed still stops feed");
        assertTrue(a.movingBeyondSafeSpeed(.78),"separate clear threshold prevents chatter");
        assertFalse(a.movingBeyondSafeSpeed(.76));
        assertEquals(.75,a.capMps(),1e-9);
    }
    @Test void unknownMeasuredSpeedNeverPassesAnActiveShotGate() {
        ShotAim a=aim();a.start(ShotAim.Mode.SCORE,0);
        stand(a,HUB_X+3,HUB_Y,0,60);
        assertTrue(a.movingBeyondSafeSpeed(Double.NaN));
        assertTrue(a.movingBeyondSafeSpeed(Double.POSITIVE_INFINITY));
        assertTrue(a.movingBeyondSafeSpeed(-.1));
        assertFalse(a.movingBeyondSafeSpeed(.5));
        a.stop();assertFalse(a.movingBeyondSafeSpeed(Double.NaN));
    }
}
