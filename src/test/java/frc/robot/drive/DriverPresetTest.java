package frc.robot.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.drive.FieldAssist.Mode;
import org.junit.jupiter.api.Test;

class DriverPresetTest {

  @Test
  void aPresetIsChosenByNameAndAnUnknownNameChangesNothing() {
    assertEquals(DriverPreset.NEW_DRIVER, DriverPreset.parse("new driver", DriverPreset.NEUTRAL));
    assertEquals(DriverPreset.NEW_DRIVER, DriverPreset.parse(" New-Driver ", DriverPreset.NEUTRAL));
    assertEquals(DriverPreset.VETERAN, DriverPreset.parse("veteran", DriverPreset.NEUTRAL));
    assertEquals(DriverPreset.VETERAN, DriverPreset.parse("typo", DriverPreset.VETERAN), "a typo keeps the last one");
    assertEquals(DriverPreset.NEUTRAL, DriverPreset.parse(null, DriverPreset.NEUTRAL));
  }

  @Test
  void everyPresetIsDrivableAndVeteranStartsUnassisted() {
    for (DriverPreset p : DriverPreset.values()) {
      assertTrue(p.speedCap > 0.2 && p.speedCap <= 1.0, p + " cap");
      assertTrue(p.accelMpsSq >= 4.0 && p.decelMpsSq >= p.accelMpsSq, p + ": it stops at least as hard as it launches");
      assertTrue(p.holdKp > 0.0, p + " hold");
      // Field steering is opt-in; none of the profiles starts on FULL.
      assertFalse(p.assistLevel.usesField(), p + " starts without field steering");
    }
    assertEquals(AssistLevel.LIGHT, DriverPreset.NEUTRAL.assistLevel);
    assertEquals(AssistLevel.LIGHT, DriverPreset.NEW_DRIVER.assistLevel);
    assertEquals(AssistLevel.OFF, DriverPreset.VETERAN.assistLevel);
    assertFalse(DriverPreset.VETERAN.assistLevel.smooths(), "VETERAN must not request heading hold");
    assertEquals(1.0, DriverPreset.VETERAN.speedCap, "unassisted profile keeps full speed");
    assertTrue(DriverPreset.NEW_DRIVER.speedCap < DriverPreset.NEUTRAL.speedCap, "a new driver gets a lower cap");
    assertTrue(DriverPreset.NEW_DRIVER.accelMpsSq < DriverPreset.NEUTRAL.accelMpsSq, "and a gentler launch");
  }

  @Test
  void theAssistLevelStepsAndStopsAtItsEnds() {
    assertEquals(AssistLevel.LIGHT, AssistLevel.OFF.up());
    assertEquals(AssistLevel.FULL, AssistLevel.LIGHT.up());
    assertEquals(AssistLevel.FULL, AssistLevel.FULL.up());
    assertEquals(AssistLevel.OFF, AssistLevel.OFF.down());
    assertFalse(AssistLevel.OFF.smooths());
    assertTrue(AssistLevel.LIGHT.smooths());
    assertFalse(AssistLevel.LIGHT.usesField(), "the field assists are FULL only");
    assertTrue(AssistLevel.FULL.usesField());
  }

  @Test
  void anEngagedFieldAssistStaysUntilWellClearOfItsThreshold() {
    // The trench assist engages above 0.75 m/s. At 0.6 it does not engage, but it does not drop out.
    assertEquals(Mode.NONE, FieldAssist.choose(2.5, 1.0, 0.6, 0.0, true, true, Mode.NONE));
    assertEquals(Mode.TRENCH, FieldAssist.choose(2.5, 1.0, 0.6, 0.0, true, true, Mode.TRENCH));
    assertEquals(Mode.NONE, FieldAssist.choose(2.5, 1.0, 0.4, 0.0, true, true, Mode.TRENCH), "under 60%: out");
    // The bump: 0.5 m/s to engage, 0.3 to stay.
    assertEquals(Mode.NONE, FieldAssist.choose(3.3, 2.5, 0.4, 0.0, true, true, Mode.NONE));
    assertEquals(Mode.BUMP, FieldAssist.choose(3.3, 2.5, 0.4, 0.0, true, true, Mode.BUMP));
    assertEquals(Mode.NONE, FieldAssist.choose(3.3, 2.5, 0.2, 0.0, true, true, Mode.BUMP));
  }
}
