package frc.robot.managers;

import static org.junit.jupiter.api.Assertions.assertEquals;

import frc.robot.power.PowerState;
import org.junit.jupiter.api.Test;

/** The power state RobotManager asks for on entering each of its states: 581's afterTransition requests. */
class RobotManagerPowerTest {

    private static PowerState near(RobotManagerState s) {
        return RobotManager.powerFor(s, false, 2.4, 6.0);
    }

    @Test
    void everyStateAsks581sPowerState() {
        assertEquals(PowerState.IDLE, near(RobotManagerState.IDLE));
        assertEquals(PowerState.IDLE, near(RobotManagerState.UNJAM));
        for (RobotManagerState s : new RobotManagerState[] {RobotManagerState.PREPARE_FORCE_SCORE,
                RobotManagerState.FORCE_SCORE, RobotManagerState.PREPARE_FALLBACK_SCORE, RobotManagerState.FALLBACK_SCORE,
                RobotManagerState.WARMUP_SCORE, RobotManagerState.PREPARE_SCORE, RobotManagerState.SCORE}) {
            assertEquals(PowerState.SCORING, near(s), s.name());
        }
        for (RobotManagerState s : new RobotManagerState[] {RobotManagerState.PREPARE_FALLBACK_FEED,
                RobotManagerState.PREPARE_FEED, RobotManagerState.FEED, RobotManagerState.FALLBACK_FEED,
                RobotManagerState.WARMUP_FEED}) {
            assertEquals(PowerState.FEEDING, near(s), s.name());
        }
    }

    @Test
    void scoringFromPastThreeMetresOrInTheLastFiveSecondsAsksForMore() {
        // 581's 3.0 m threshold: close scoring is about 2.38 m from the hub, next to the trench about 2.90 m.
        assertEquals(PowerState.SCORING_FAR, RobotManager.powerFor(RobotManagerState.SCORE, false, 3.5, 6.0));
        assertEquals(PowerState.SCORING, RobotManager.powerFor(RobotManagerState.SCORE, false, 2.9, 6.0));
        assertEquals(PowerState.BEAST_MODE, RobotManager.powerFor(RobotManagerState.SCORE, true, 3.5, 6.0));
        // Only the aimed scoring states look at the distance; the force and fallback shots do not.
        assertEquals(PowerState.SCORING, RobotManager.powerFor(RobotManagerState.FORCE_SCORE, true, 3.5, 6.0));
    }

    @Test
    void feedingFromPastEightAndAHalfMetresAsksForTheFarFeed() {
        assertEquals(PowerState.FEEDING_FAR, RobotManager.powerFor(RobotManagerState.FEED, false, 2.4, 9.0));
        assertEquals(PowerState.FEEDING_FAR, RobotManager.powerFor(RobotManagerState.FALLBACK_FEED, false, 2.4, 9.0));
        assertEquals(PowerState.FEEDING, RobotManager.powerFor(RobotManagerState.PREPARE_FALLBACK_FEED, false, 2.4, 9.0),
                "581 asks the preparing fallback feed for plain feeding");
    }

    @Test
    void nearAndFarShuttlesGetScoringShooterPowerWithoutRaisingFeederOrDriveLimits() {
        for (double distance : new double[] {6.0, 9.0, 13.6}) {
            for (RobotManagerState state : new RobotManagerState[] {
                    RobotManagerState.PREPARE_FEED, RobotManagerState.FEED}) {
                PowerState power = RobotManager.powerFor(state, false, 2.4, distance);
                assertEquals(50.0, power.shooterA);
                assertEquals(distance > 8.5 ? 15.0 : 30.0, power.feederA);
                assertEquals(distance > 8.5 ? 15.0 : 30.0, power.conveyorA);
                assertEquals(40.0, power.driveSupplyA());
            }
        }
    }

    @Test
    void theScoringAndFeedingStatesAskAgainEveryLoopAndTheRestOnlyOnEntering() {
        // Beast mode starting in the middle of a SCORE stretch reaches the power manager the next loop.
        assertEquals(PowerState.BEAST_MODE, RobotManager.powerWhileIn(RobotManagerState.SCORE, true, 2.4, 6.0));
        // 581's preparing fallback feed asks plain feeding on entering, then the smart choice every loop.
        assertEquals(PowerState.FEEDING_FAR,
                RobotManager.powerWhileIn(RobotManagerState.PREPARE_FALLBACK_FEED, false, 2.4, 9.0));
        for (RobotManagerState s : new RobotManagerState[] {RobotManagerState.IDLE, RobotManagerState.UNJAM,
                RobotManagerState.FORCE_SCORE, RobotManagerState.WARMUP_SCORE, RobotManagerState.FALLBACK_SCORE}) {
            assertEquals(null, RobotManager.powerWhileIn(s, true, 3.5, 9.0), s.name());
        }
    }

    @Test
    void anUnknownDistanceGetsTheNearState() {
        assertEquals(PowerState.SCORING, RobotManager.powerFor(RobotManagerState.SCORE, false, Double.NaN, Double.NaN));
        assertEquals(PowerState.FEEDING, RobotManager.powerFor(RobotManagerState.FEED, false, Double.NaN, Double.NaN));
    }
}
