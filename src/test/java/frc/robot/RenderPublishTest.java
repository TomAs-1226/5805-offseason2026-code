package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import frc.lib.catalyst.subsystems.swerve.SwerveSubsystem;
import frc.robot.generated.TunerConstants;
import frc.robot.sim.MapleSimSwerve;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.Arena2026Rebuilt;
import org.junit.jupiter.api.Test;

/**
 * Proves the simulation actually streams something for AdvantageScope to draw.
 *
 * <p>Worth a test because every failure here is silent: a wrong game-piece type name just yields an
 * empty array, and an empty field in AdvantageScope looks identical to "the sim isn't running".
 */
class RenderPublishTest {
  @Test
  void publishesRobotPoseAndFuelForAdvantageScope() throws InterruptedException {
    assert HAL.initialize(500, 0);

    // SimulatedArena.overrideInstance is global static state, and SwerveSimTest sets it to the
    // bare evergreen field — which has no game pieces on it. Without claiming the real 2026 arena
    // here, this test passes alone and fails in a suite, purely on ordering.
    SimulatedArena.overrideInstance(new Arena2026Rebuilt());
    DriverStationSim.setEnabled(true);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.notifyNewData();
    Thread.sleep(100);

    var drivetrain = TunerConstants.createDrivetrain();
    var drive =
        new SwerveSubsystem(drivetrain, TunerConstants.kSpeedAt12Volts.in(MetersPerSecond), null);
    var sim = new MapleSimSwerve(drive, drivetrain);
    sim.resetPose(new Pose2d(2.0, 4.0, edu.wpi.first.math.geometry.Rotation2d.kZero));

    var nt = NetworkTableInstance.getDefault();
    var poseSub = nt.getTable("Sim").getStructTopic("TruePose", Pose2d.struct).subscribe(null);
    var fuelSub =
        nt.getTable("Sim").getStructArrayTopic("Fuel", Pose3d.struct).subscribe(new Pose3d[0]);

    for (int i = 0; i < 10; i++) {
      sim.update();
      Thread.sleep(20);
    }

    assertTrue(poseSub.get() != null, "Sim/TruePose never published — nothing to draw");

    // The default 2026 arena starts with fuel on the field. If this is 0, FUEL_TYPE is wrong and
    // the field renders empty with no error anywhere.
    assertTrue(
        fuelSub.get().length > 0,
        "Sim/Fuel published 0 pieces — check that maple-sim's game-piece type name is still \"Fuel\"");

    HAL.shutdown();
  }
}
