package frc.robot;

import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.AllianceStationID;

/** {@link SharedControlScenario} on the Blue Alliance. */
class SharedControlBlueSimTest {
  @Test
  void teleopAndTheDriveLegsBehaveOnBlue() throws Exception {
    SharedControlScenario.run(AllianceStationID.BLUE_1);
  }
}
