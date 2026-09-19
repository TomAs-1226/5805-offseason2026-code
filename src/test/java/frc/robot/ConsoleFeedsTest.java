package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/** The Driver Station state and match clock, in the shape Catalyst Console decodes them. */
class ConsoleFeedsTest {

  @Test
  void theControlWordUsesTheBitsTheConsoleDecodes() {
    // Catalyst Console's BIT table: enabled 1, auto 2, test 4, estop 8, fms 16, ds 32.
    assertEquals(0, ConsoleFeeds.controlWord(false, false, false, false, false, false));
    assertEquals(1, ConsoleFeeds.controlWord(true, false, false, false, false, false));
    assertEquals(2, ConsoleFeeds.controlWord(false, true, false, false, false, false));
    assertEquals(4, ConsoleFeeds.controlWord(false, false, true, false, false, false));
    assertEquals(8, ConsoleFeeds.controlWord(false, false, false, true, false, false));
    assertEquals(16, ConsoleFeeds.controlWord(false, false, false, false, true, false));
    assertEquals(32, ConsoleFeeds.controlWord(false, false, false, false, false, true));
    // Enabled in autonomous with the Driver Station attached and no field.
    assertEquals(1 | 2 | 32, ConsoleFeeds.controlWord(true, true, false, false, false, true));
  }

  @Test
  void noMatchClockIsNotAClockAtZero() {
    assertTrue(Double.isNaN(ConsoleFeeds.matchTime(-1.0)), "WPILib's -1 means no match time");
    assertTrue(Double.isNaN(ConsoleFeeds.matchTime(Double.NaN)));
    assertEquals(0.0, ConsoleFeeds.matchTime(0.0), 0.0);
    assertEquals(134.5, ConsoleFeeds.matchTime(134.5), 0.0);
  }
}
