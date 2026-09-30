package frc.robot.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.drive.DriveOwner.Owner;
import org.junit.jupiter.api.Test;

class DriveOwnerTest {

  @Test
  void theOperatorTakesTheDriveAndGivesItBack() {
    DriveOwner d = new DriveOwner();
    assertEquals(Owner.DRIVER, d.owner(false, false));
    assertEquals(Owner.DRIVER_AIMED, d.owner(false, true));
    d.toggleOperator();
    assertTrue(d.operatorHasDrive());
    assertEquals(Owner.OPERATOR, d.owner(false, false));
    assertEquals(Owner.OPERATOR_AIMED, d.owner(false, true));
    assertEquals(Owner.AUTO, d.owner(true, false), "autonomous is always the routine's");
    d.toggleOperator();
    assertEquals(Owner.DRIVER, d.owner(false, false));
  }

  @Test
  void theGovernorSlowsTheDriverAndNeverTheOperator() {
    DriveOwner d = new DriveOwner();
    assertEquals(1.0, d.speedFactor());
    d.cycleGovernor();
    assertEquals(0.7, d.speedFactor());
    d.cycleGovernor();
    assertEquals(0.45, d.speedFactor());
    d.toggleOperator();
    assertEquals(1.0, d.speedFactor(), "the operator drives at full speed");
    d.driverHasDrive();
    assertFalse(d.operatorHasDrive());
    assertEquals(0.45, d.speedFactor(), "teleop's start hands back the drive but keeps the governor");
    d.cycleGovernor();
    assertEquals(1.0, d.speedFactor(), "from the slowest back to full");
  }
}
