package frc.robot.hub;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class HubActivityBeastModeTest {

    @Test
    void beastModeIsTheLastFiveSecondsOfTeleopWithTheHubScheduleInUse() {
        // The match is 163 s from auto's start (FmsUtil.ENDGAME_DURATION): beast mode after 158 s.
        assertFalse(HubActivity.beastModeAt(true, true, 158.0));
        assertTrue(HubActivity.beastModeAt(true, true, 158.1));
        assertTrue(HubActivity.beastModeAt(true, true, 162.9));
        assertFalse(HubActivity.beastModeAt(true, true, 100.0), "mid-match");
        assertFalse(HubActivity.beastModeAt(false, true, 160.0), "not in teleop");
        assertFalse(HubActivity.beastModeAt(true, false, 160.0), "the hub schedule switched off");
    }
}
