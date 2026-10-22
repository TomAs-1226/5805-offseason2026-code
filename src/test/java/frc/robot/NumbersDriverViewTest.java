package frc.robot;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

class NumbersDriverViewTest {
  private NumbersDriverView.Input input(double now, double x, String alliance, double heading,
      double vx, double vy) {
    return new NumbersDriverView.Input(now, now - .02, x, 4, heading, true, alliance,
        true, true, now - .02, vx, vy, .5);
  }

  @Test void allZonesMirrorWithKnownAllianceAndUsePhysicalObstacleLines() {
    for (String alliance : new String[] {"blue", "red"}) {
      var view = new NumbersDriverView();
      boolean red = alliance.equals("red");
      assertEquals("home", view.update(input(1, red ? 13 : 3, alliance, 0, 0, 0)).orElseThrow().zone());
      assertEquals("neutral", view.update(input(2, 8, alliance, 0, 0, 0)).orElseThrow().zone());
      assertEquals("opponent", view.update(input(3, red ? 3 : 13, alliance, 0, 0, 0)).orElseThrow().zone());
      assertEquals("home", view.update(input(4, red ? 12 : 4.3, alliance, 0, 0, 0)).orElseThrow().zone());
    }
  }

  @Test void convertsFieldIntentToRobotLeftAndReverseAtEveryHeading() {
    for (int degrees = 0; degrees < 360; degrees += 15) {
      double h = Math.toRadians(degrees);
      var state = new NumbersDriverView().update(input(1, 8, "red", h,
          -2 * Math.cos(h) - Math.sin(h), -2 * Math.sin(h) + Math.cos(h))).orElseThrow();
      assertEquals(-2, state.robotRelativeVxMps(), 1e-12);
      assertEquals(1, state.robotRelativeVyMps(), 1e-12);
      assertTrue(state.commandFresh());
    }
  }

  @Test void badOrStalePositionAndUnknownAllianceCannotProduceZoneClaims() {
    var cases = new NumbersDriverView.Input[] {
        new NumbersDriverView.Input(1, .7, 8, 4, 0, true, "red", true, true, 1, 1, 0, 0),
        new NumbersDriverView.Input(1, 1.1, 8, 4, 0, true, "red", true, true, 1, 1, 0, 0),
        new NumbersDriverView.Input(1, 1, 8, 4, 0, true, "unknown", true, true, 1, 1, 0, 0),
        new NumbersDriverView.Input(1, 1, 8, 4, 0, false, "red", true, true, 1, 1, 0, 0),
        input(1, -1, "red", 0, 0, 0), input(1, Double.NaN, "red", 0, 0, 0),
        input(1, 8, "red", Double.NaN, 0, 0)};
    for (var candidate : cases) {
      var state = new NumbersDriverView().update(candidate).orElseThrow();
      assertEquals("unknown", state.zone());
      assertFalse(state.poseTrusted());
      assertFalse(state.json().contains("NaN"));
      assertFalse(state.json().contains("Infinity"));
    }
  }

  @Test void disabledAutonomousAndExpiredRequestsAreNotLiveDriverIntent() {
    for (var candidate : new NumbersDriverView.Input[] {
        new NumbersDriverView.Input(1, 1, 8, 4, 0, true, "red", false, true, 1, -1, 2, 0),
        new NumbersDriverView.Input(1, 1, 8, 4, 0, true, "red", true, false, 1, -1, 2, 0),
        new NumbersDriverView.Input(1, 1, 8, 4, 0, true, "red", true, true, .7, -1, 2, 0),
        new NumbersDriverView.Input(1, 1, 8, 4, 0, true, "red", true, true, 1.1, -1, 2, 0),
        new NumbersDriverView.Input(1, 1, 8, 4, 0, true, "red", true, true, 1, Double.NaN, 2, 0)}) {
      var state = new NumbersDriverView().update(candidate).orElseThrow();
      assertFalse(state.commandFresh());
      assertEquals(0, state.robotRelativeVxMps());
      assertEquals(0, state.robotRelativeVyMps());
    }
  }

  @Test void heartbeatHasAtomicFiniteJsonAndIsRateLimitedWithoutFreezingOnClockReset() {
    var view = new NumbersDriverView();
    var first = view.update(input(5, 8, "red", 0, 1, 2)).orElseThrow();
    assertTrue(view.update(input(5.02, 8, "red", 0, 1, 2)).isEmpty());
    var next = view.update(input(5.10, 8, "red", 0, 1, 2)).orElseThrow();
    assertEquals(first.sequence() + 1, next.sequence());
    assertEquals(next.sequence() + 1,
        view.update(input(1, 8, "red", 0, 1, 2)).orElseThrow().sequence());
    assertTrue(first.json().startsWith("{\"schemaVersion\":1,\"sequence\":1,"));
    assertTrue(first.json().contains("\"zone\":\"neutral\""));
    assertTrue(first.json().contains("\"commandFresh\":true"));
  }
}
