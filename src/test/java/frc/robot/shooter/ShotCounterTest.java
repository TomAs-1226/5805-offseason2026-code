package frc.robot.shooter;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

class ShotCounterTest {

  @Test
  void aBallLeavingTheTowerWhileShootingIsAShot() {
    ShotCounter c = new ShotCounter();
    c.update(true, false);
    c.update(false, false);
    assertEquals(0, c.shots(), "not shooting: a ball moving in the hopper is not a shot");
    c.update(true, true);
    c.update(false, true);
    c.update(true, true);
    c.update(true, true);
    c.update(false, true);
    assertEquals(2, c.shots());
    c.reset();
    assertEquals(0, c.shots());
  }
}
