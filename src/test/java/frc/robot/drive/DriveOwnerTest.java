package frc.robot.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;

import frc.robot.drive.DriveOwner.Owner;
import org.junit.jupiter.api.Test;

class DriveOwnerTest {

  @Test
  void anAutoDrivesInAutonomousAndTheDriverOtherwise() {
    assertEquals(Owner.AUTO, DriveOwner.of(true, false));
    assertEquals(Owner.AUTO, DriveOwner.of(true, true), "an auto's own aimed shot is still the auto");
    assertEquals(Owner.DRIVER, DriveOwner.of(false, false));
    assertEquals(Owner.DRIVER_AIMED, DriveOwner.of(false, true), "the aim has the heading, the driver the rest");
  }
}
