package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.networktables.NetworkTableEntry;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;

/**
 * The pit's switch for measuring the intake's and the hood's travel by hand
 * ({@code /Catalyst/Numbers/Setup/MeasureTravel}), on the whole robot in simulation: it only runs
 * disabled, both mechanisms let go while it is on, and enabling the robot ends it.
 */
class TravelSetupSimTest {

  private static void run(Numbers robot, int loops) throws InterruptedException {
    for (int i = 0; i < loops; i++) {
      robot.periodic();
      Thread.sleep(20);
    }
  }

  private static void enabled(boolean on) throws InterruptedException {
    DriverStationSim.setEnabled(on);
    DriverStationSim.notifyNewData();
    Thread.sleep(60);
  }

  private static void slideIntake(Numbers robot, double inches) throws InterruptedException {
    var differential = robot.deploy.getMechanism().getDifferentialMechanism();
    differential.getLeader().setPosition(inches);
    differential.getFollower().setPosition(inches);
    run(robot, 3);
  }

  private static void turnHood(Numbers robot, double degrees) throws InterruptedException {
    robot.hood.getMechanism().getMotor().getTalonFX().setPosition(degrees / 360.0);
    run(robot, 3);
  }

  @Test
  void travelIsMeasuredOnlyDisabledAndEnablingEndsIt() throws Exception {
    assert HAL.initialize(500, 0);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
    enabled(false);

    Numbers robot = new Numbers();
    run(robot, 10);
    NetworkTableEntry measure = NetworkTableInstance.getDefault().getEntry(NumbersTunables.MEASURE_TRAVEL);
    NetworkTableEntry status =
        NetworkTableInstance.getDefault().getEntry("/Catalyst/Numbers/Setup/Travel/Status");

    // ---- Enabled, it is refused and switches itself back off.
    enabled(true);
    robot.startTeleop();
    run(robot, 5);
    assertTrue(robot.deploy.hasHomed(), "the first enable gave the intake its zero, with no drive");
    assertTrue(robot.hood.hasHomed());
    measure.setBoolean(true);
    run(robot, 5);
    assertFalse(robot.travelSetup.measuring(), "not with the robot enabled");
    assertFalse(measure.getBoolean(true), "the switch went back off");
    assertTrue(status.getString("").contains("DISABLED"), status.getString(""));
    robot.endTeleop();
    enabled(false);
    run(robot, 5);

    // ---- Disabled: both let go, and the two ends are whatever a person moves them to.
    measure.setBoolean(true);
    run(robot, 5);
    assertTrue(robot.travelSetup.measuring());
    assertTrue(robot.deploy.measuringHandTravel());
    assertTrue(robot.hood.measuringHandTravel());
    assertFalse(robot.deploy.hasHomed(), "while it is measured the intake takes no command");
    assertFalse(robot.hood.hasHomed());
    slideIntake(robot, 5.0);
    slideIntake(robot, 11.0);
    slideIntake(robot, 8.0);
    turnHood(robot, 11.0);
    turnHood(robot, 44.0);
    turnHood(robot, 20.0);
    measure.setBoolean(false);
    run(robot, 5);
    assertFalse(robot.travelSetup.measuring());
    String said = status.getString("");
    System.out.println("[travel setup] " + said);
    assertTrue(said.contains("Intake: intake travel") && said.contains("saved"), said);
    assertTrue(said.contains("Hood: hood travel 33.0 deg"), said);
    assertTrue(robot.deploy.hasHomed(), "measured, it has its zero where it was left");
    assertTrue(robot.hood.hasHomed());
    assertEquals("MEASURED", robot.deploy.zeroFrom());
    assertEquals("MEASURED", robot.hood.zeroFrom());

    // ---- Left on, it ends the moment the robot is enabled: nobody drives with the intake loose.
    measure.setBoolean(true);
    run(robot, 5);
    assertTrue(robot.travelSetup.measuring());
    enabled(true);
    run(robot, 5);
    assertFalse(robot.travelSetup.measuring(), "enabling ended it");
    assertFalse(measure.getBoolean(true));
    assertTrue(status.getString("").contains("ended because the robot was enabled"), status.getString(""));
    // Nothing was moved that time, so both keep the zero and the travel they had.
    assertTrue(robot.deploy.hasHomed());
    assertTrue(robot.hood.hasHomed());
    enabled(false);
    HAL.shutdown();
  }
}
