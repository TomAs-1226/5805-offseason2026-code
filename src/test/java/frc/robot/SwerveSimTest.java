package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.lib.catalyst.subsystems.swerve.SwerveSubsystem;
import frc.robot.generated.TunerConstants;
import frc.robot.sim.MapleSimSwerve;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.seasonspecific.evergreen.ArenaEvergreen;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Proves the drive base is real: that Catalyst's SwerveSubsystem constructs against our
 * TunerConstants, and that commanding it moves a robot with mass, grip, and walls.
 *
 * <p>The movement assertion is the one that earns its keep. It runs against maple-sim's physics via
 * {@link MapleSimSwerve}, so it fails if any link in that chain breaks — the TalonFX voltage
 * bridge, the CANcoder feedback the steer loop depends on, or the {@code setSimPose} seam that ties
 * Catalyst's odometry back to the physics world. Each of those failed at least once while this was
 * being written, and each failed in a way that looked nothing like its cause.
 */
class SwerveSimTest {
  /**
   * Somewhere with clear space around it. The 2026 field has real structures in it, and driving a
   * few metres from the middle puts the robot into one — which is maple-sim working correctly, but
   * it is not what these tests are about. {@code (2, 4)} on the empty evergreen field is open in
   * every direction.
   */
  private static final Pose2d OPEN_SPACE = new Pose2d(2.0, 4.0, Rotation2d.kZero);

  private SwerveSubsystem drive;
  private MapleSimSwerve simSwerve;

  @BeforeEach
  void setup() throws InterruptedException {
    assert HAL.initialize(500, 0);

    // A bare field: walls, no game structures. These tests ask "does the drivetrain work", not
    // "can it navigate the 2026 field", so obstacles are noise here. Robot code keeps the real
    // Arena2026Rebuilt that SimulatedArena.getInstance() gives by default.
    SimulatedArena.overrideInstance(new ArenaEvergreen(true));

    // Motors produce no output while the robot is disabled, so without this the drive base
    // sits still and the movement test below fails for a reason that has nothing to do with
    // the code under test.
    DriverStationSim.setEnabled(true);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.notifyNewData();
    Thread.sleep(100);

    var drivetrain = TunerConstants.createDrivetrain();
    drive =
        new SwerveSubsystem(drivetrain, TunerConstants.kSpeedAt12Volts.in(MetersPerSecond), null);
    simSwerve = new MapleSimSwerve(drive, drivetrain);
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
    simSwerve.resetPose(OPEN_SPACE);
    Pose2d start = simSwerve.getTruePose();

    final double commandedMPS = 2.0;
    for (int i = 0; i < 150; i++) {
      drive.driveRobotCentric(commandedMPS, 0.0, 0.0);
      drive.periodic();
      simSwerve.update();
      Thread.sleep(20);
    }

    Pose2d end = simSwerve.getTruePose();
    double travelled = end.getTranslation().getDistance(start.getTranslation());

    // ~3 s of driving. This is maple-sim's physics pose, so the robot has real mass and the
    // wheels have real grip — it accelerates rather than snapping to speed, and Catalyst's
    // open-loop voltage request means it settles below the commanded 2.0 m/s. 2 m over 3 s is a
    // floor that catches "not moving" without asserting on open-loop accuracy.
    assertTrue(
        travelled > 2.0,
        "robot barely moved in sim (travelled "
            + travelled
            + " m) — the maple-sim <-> TalonFX bridge is probably not feeding voltage through");

    // Driving straight ahead should stay on the X axis.
    assertTrue(
        Math.abs(end.getY() - start.getY()) < 0.25,
        "robot drifted sideways while driving straight: y=" + end.getY());
  }

  @Test
  void fieldCentricDrivesStraightDownfield() throws InterruptedException {
    simSwerve.resetPose(OPEN_SPACE);
    Pose2d start = simSwerve.getTruePose();

    for (int i = 0; i < 150; i++) {
      drive.driveFieldCentric(2.0, 0.0, 0.0);
      drive.periodic();
      simSwerve.update();
      Thread.sleep(20);
    }

    Pose2d end = simSwerve.getTruePose();
    assertTrue(
        end.getX() - start.getX() > 2.0,
        "field-centric +X should travel downfield; moved " + (end.getX() - start.getX()) + " m");
    assertTrue(
        Math.abs(end.getY() - start.getY()) < 0.25,
        "field-centric +X drifted sideways: y=" + end.getY());
  }

  @Test
  void fieldCentricIsFieldCentric_robotFacing90StillTravelsPlusX() throws InterruptedException {
    // The property that DEFINES field-centric: the commanded +X is the FIELD's +X regardless of
    // which way the robot faces. Spawn facing 90 deg; the robot must crab sideways in its own
    // frame and still travel +X on the field. A robot-centric bug here shows up as motion in +Y.
    simSwerve.resetPose(new Pose2d(OPEN_SPACE.getX(), OPEN_SPACE.getY(), Rotation2d.kCCW_90deg));
    Pose2d start = simSwerve.getTruePose();

    for (int i = 0; i < 150; i++) {
      drive.driveFieldCentric(2.0, 0.0, 0.0);
      drive.periodic();
      simSwerve.update();
      Thread.sleep(20);
    }

    Pose2d end = simSwerve.getTruePose();
    assertTrue(
        end.getX() - start.getX() > 2.0,
        "field +X with robot facing 90 deg should still travel field +X; moved "
            + (end.getX() - start.getX())
            + " m");
    assertTrue(
        Math.abs(end.getY() - start.getY()) < 0.3,
        "field +X leaked into field Y (robot-centric behavior?): y drift = "
            + (end.getY() - start.getY()));
    assertTrue(
        Math.abs(end.getRotation().minus(Rotation2d.kCCW_90deg).getDegrees()) < 10.0,
        "heading should hold ~90 deg while crabbing; ended at " + end.getRotation().getDegrees());
  }

  @Test
  void catalystOdometryTracksThePhysicsWorld() throws InterruptedException {
    simSwerve.resetPose(OPEN_SPACE);

    for (int i = 0; i < 100; i++) {
      drive.driveRobotCentric(1.5, 0.0, 0.0);
      drive.periodic();
      simSwerve.update();
      Thread.sleep(20);
    }

    // setSimPose() should be pinning Catalyst's estimator to the physics truth. If the bridge is
    // wired but this seam is not, the robot moves in the physics world while Catalyst's own pose
    // sits at the origin — which would make every downstream consumer (aiming, autos) wrong.
    double error =
        drive.getPose().getTranslation().getDistance(simSwerve.getTruePose().getTranslation());
    assertTrue(
        error < 0.05,
        "Catalyst's pose has diverged from the physics pose by " + error + " m — check setSimPose");
  }
}
