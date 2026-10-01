package frc.robot;

import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.AllianceStationID;

/** {@link SharedControlScenario} on the Red Alliance. */
class SharedControlRedSimTest {
  @Test
  void teleopAndTheDriveLegsBehaveOnRed() throws Exception {
    SharedControlScenario.run(AllianceStationID.RED_1);
  }
}
