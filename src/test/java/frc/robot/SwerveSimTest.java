package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.lib.catalyst.subsystems.swerve.SwerveSubsystem;
import frc.robot.generated.TunerConstants;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Proves the drive base is real: that Catalyst's SwerveSubsystem constructs against our
 * TunerConstants, and that commanding it moves the simulated robot.
 *
 * <p>The movement assertion is the one that earns its keep. Catalyst's SwerveSubsystem has no sim
 * thread of its own — it only exposes {@code setSimPose()}, which teleports. Without {@link
 * frc.robot.generated.TunerConstants.TunerSwerveDrivetrain}'s {@code startSimThread()} pumping
 * {@code updateSimState()}, the pose never changes and this test fails.
 */
class SwerveSimTest {
  private SwerveSubsystem drive;

  @BeforeEach
  void setup() throws InterruptedException {
    assert HAL.initialize(500, 0);

    // Motors produce no output while the robot is disabled, so without this the drive base
    // sits still and the movement test below fails for a reason that has nothing to do with
    // the code under test.
    DriverStationSim.setEnabled(true);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.notifyNewData();
    Thread.sleep(100);

    drive =
        new SwerveSubsystem(
            TunerConstants.createDrivetrain(),
            TunerConstants.kSpeedAt12Volts.in(MetersPerSecond),
            null);
  }

  @AfterEach
  void teardown() {
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    HAL.shutdown();
  }

  @Test
  void constructsAndReportsAPose() {
    assertNotNull(drive.getPose(), "SwerveSubsystem should report a pose immediately");
    assertTrue(drive.getMaxSpeedMPS() > 0, "max speed should come from kSpeedAt12Volts");
  }

  @Test
  void maxAngularRateIsDerivedFromModuleGeometry() {
    // Catalyst derives this as maxSpeedMPS / moduleLocation.getNorm() rather than taking it
    // as a parameter. With the practice bot's 22 x 23.5 in wheelbase the module norm is
    // ~0.41 m, so the rate should land in a physically sane band.
    double rate = drive.getMaxAngularRate();
    assertTrue(rate > 1.0 && rate < 50.0, "implausible max angular rate: " + rate);
  }

  @Test
  void commandingTheDriveMovesTheSimulatedRobot() throws InterruptedException {
    drive.resetPose(new Pose2d());
    Pose2d start = drive.getPose();

    final double commandedMPS = 2.0;
    for (int i = 0; i < 150; i++) {
      drive.driveRobotCentric(commandedMPS, 0.0, 0.0);
      drive.periodic();
      Thread.sleep(20);
    }

    Pose2d end = drive.getPose();
    double travelled = end.getTranslation().getDistance(start.getTranslation());

    // ~3 s of driving. Catalyst hardcodes DriveRequestType.OpenLoopVoltage, so the robot
    // settles around 85% of the commanded speed rather than tracking it; 2 m is a floor that
    // catches "not moving" without asserting on open-loop accuracy.
    assertTrue(
        travelled > 2.0,
        "robot barely moved in sim (travelled "
            + travelled
            + " m) — check that the Phoenix sim thread is running and the DS is enabled");

    // Driving straight ahead should stay on the X axis.
    assertTrue(
        Math.abs(end.getY() - start.getY()) < 0.25,
        "robot drifted sideways while driving straight: y=" + end.getY());
  }
}
