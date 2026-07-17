package frc.robot.sim;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import frc.lib.catalyst.subsystems.swerve.SwerveSubsystem;
import frc.robot.generated.TunerConstants;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.COTS;
import org.ironmaple.simulation.drivesims.SelfControlledSwerveDriveSimulation;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.drivesims.SwerveModuleSimulation;
import org.ironmaple.simulation.drivesims.configs.DriveTrainSimulationConfig;
import org.ironmaple.simulation.drivesims.configs.SwerveModuleSimulationConfig;

/**
 * Runs the drivetrain inside maple-sim's physics world instead of Phoenix's built-in simulation.
 *
 * <p>Phoenix's own sim is kinematic: tell a wheel to spin and it spins, forever, through walls.
 * maple-sim runs real physics — mass, wheel friction, slip, and collisions with the field.
 *
 * <h2>How this bridges (and why at the mechanism level)</h2>
 *
 * Every loop, {@link #update()} reads the module <b>targets</b> Phoenix computed from the last
 * drive request ({@code drivetrain.getState().ModuleTargets}), hands them to maple-sim's {@link
 * SelfControlledSwerveDriveSimulation} — which chases them with its own module closed-loops inside
 * the physics — and then pins Catalyst's odometry to the physics pose via {@link
 * SwerveSubsystem#setSimPose}.
 *
 * <p>A first version of this class bridged at the <b>device</b> level instead: each TalonFX and
 * CANcoder sim state written from maple-sim motors every sub-tick, so Phoenix's real control loops
 * ran in sim. That is higher fidelity on paper and was a reliability disaster in practice — the
 * steer loops closed through {@code FusedCANcoder} sim states whose rotor/encoder/offset/inversion
 * conventions all had to be reproduced exactly, and getting any of them subtly wrong made the loop
 * <i>marginally stable</i>: some runs drove straight, other runs a module latched 90 degrees off
 * and the robot pirouetted. Run-to-run nondeterminism in a simulator is worse than lower fidelity.
 * The mechanism-level bridge has no device sim states to corrupt, so that entire failure class is
 * gone.
 *
 * <p>The trade: Phoenix's device-side behavior (its exact steer PID, current limits, voltage sag)
 * is not what is being simulated — maple-sim's module model chases the same targets instead. For
 * verifying robot <i>logic</i> against field <i>physics</i>, that is the right fidelity.
 *
 * <p>{@code disableInternalSim()} is still required: Catalyst's internal Phoenix sim thread would
 * advance its own kinematic model between our pose pins and fight the physics.
 *
 * <p>Simulation only. Constructing this on a real robot throws.
 */
public class MapleSimSwerve {
  /**
   * Robot mass including bumpers and battery.
   *
   * <p>TODO(5805): a guess, in the normal range for a competition swerve bot. Weigh ours. Mass
   * drives acceleration and collision behavior, so a bad number makes the physics plausible-looking
   * but wrong.
   */
  private static final double ROBOT_MASS_LBS = 115.0;

  /** TODO(5805): measure. Bumper size only matters for collisions, so a rough value is fine. */
  private static final double BUMPER_LENGTH_INCHES = 35.0;

  private static final double BUMPER_WIDTH_INCHES = 35.0;

  /**
   * Coefficient of friction between wheel and carpet. 1.2 is maple-sim's default for a typical
   * tread; lower it if the sim robot accelerates harder than the real one.
   */
  private static final double WHEEL_COF = 1.2;

  /**
   * Sim voltage needed to overcome friction. From the same values Tuner X emitted into
   * TunerConstants for Phoenix's own sim; private there, so repeated rather than imported.
   */
  private static final double FRICTION_VOLTAGE_DRIVE = 0.2;

  private static final double FRICTION_VOLTAGE_STEER = 0.3;

  /**
   * Rotational inertia of a module's steering assembly, in kg·m².
   *
   * <p>Do <b>not</b> use {@code TunerConstants.FrontLeft.SteerInertia}. Tuner X emits 0.0005 there,
   * a tuning knob for Phoenix's simplified sim, not a physical measurement — maple-sim's presets
   * use 0.03, sixty times larger. Feeding the Phoenix number to a real physics engine makes the
   * steering accelerate ~60x too hard and the module control diverge.
   */
  private static final double STEER_MOI_KG_M2 = 0.03;

  /**
   * maple-sim's name for the 2026 game piece. Getting this wrong is silent — you just get an empty
   * array and an empty field in AdvantageScope.
   */
  private static final String FUEL_TYPE = "Fuel";

  private final SwerveDriveSimulation driveSim;
  private final SelfControlledSwerveDriveSimulation selfSim;
  private final SwerveSubsystem swerve;
  private final TunerConstants.TunerSwerveDrivetrain drivetrain;

  private final edu.wpi.first.networktables.StructPublisher<Pose2d> truePosePub =
      edu.wpi.first.networktables.NetworkTableInstance.getDefault()
          .getTable("Sim")
          .getStructTopic("TruePose", Pose2d.struct)
          .publish();

  private final edu.wpi.first.networktables.StructArrayPublisher<edu.wpi.first.math.geometry.Pose3d>
      fuelPub =
          edu.wpi.first.networktables.NetworkTableInstance.getDefault()
              .getTable("Sim")
              .getStructArrayTopic("Fuel", edu.wpi.first.math.geometry.Pose3d.struct)
              .publish();

  public MapleSimSwerve(SwerveSubsystem swerve, TunerConstants.TunerSwerveDrivetrain drivetrain) {
    if (!edu.wpi.first.wpilibj.RobotBase.isSimulation()) {
      throw new IllegalStateException("MapleSimSwerve is simulation-only");
    }
    this.swerve = swerve;
    this.drivetrain = drivetrain;

    // Catalyst's internal Phoenix sim would advance its own kinematic model between our pose pins
    // and fight the physics. Stand it down before it ever runs (Catalyst starts it lazily on the
    // first periodic(), so doing this in our constructor is early enough).
    swerve.disableInternalSim();

    // Module corner positions from the same constants Phoenix uses, so the two agree.
    Translation2d[] moduleLocations = drivetrain.getModuleLocations();

    // Built from TunerConstants directly rather than a COTS preset: the presets take a gearing
    // index and would quietly disagree with whatever Tuner X actually generated.
    var m = TunerConstants.FrontLeft;
    var moduleConfig =
        new SwerveModuleSimulationConfig(
            DCMotor.getKrakenX60Foc(1),
            DCMotor.getFalcon500Foc(1),
            m.DriveMotorGearRatio,
            m.SteerMotorGearRatio,
            Volts.of(FRICTION_VOLTAGE_DRIVE),
            Volts.of(FRICTION_VOLTAGE_STEER),
            Meters.of(m.WheelRadius),
            KilogramSquareMeters.of(STEER_MOI_KG_M2),
            WHEEL_COF);

    DriveTrainSimulationConfig config =
        DriveTrainSimulationConfig.Default()
            .withRobotMass(Pounds.of(ROBOT_MASS_LBS))
            .withBumperSize(Inches.of(BUMPER_LENGTH_INCHES), Inches.of(BUMPER_WIDTH_INCHES))
            .withCustomModuleTranslations(moduleLocations)
            .withGyro(COTS.ofPigeon2())
            .withSwerveModule(moduleConfig);

    driveSim = new SwerveDriveSimulation(config, new Pose2d(2.0, 4.0, new edu.wpi.first.math.geometry.Rotation2d()));
    SimulatedArena.getInstance().addDriveTrainSimulation(driveSim);
    selfSim = new SelfControlledSwerveDriveSimulation(driveSim);
  }

  /** Call once per {@code simulationPeriodic()}. Steps physics, then syncs Catalyst to it. */
  public void update() {
    // Feed Phoenix's commanded module targets to maple-sim's self-controlled modules. Targets are
    // computed request-side (kinematics of the last drive call), so they are valid even though no
    // device sim states are being written.
    var targets = drivetrain.getState().ModuleTargets;
    if (targets != null && targets.length == moduleLocationsCount()) {
      selfSim.runSwerveStates(targets);
    }

    selfSim.periodic();
    SimulatedArena.getInstance().simulationPeriodic();

    // Pin Catalyst's estimator to the physics truth. This also gives field-centric requests their
    // heading: the drivetrain's operator-perspective math reads the pose we pin here.
    swerve.setSimPose(selfSim.getActualPoseInSimulationWorld());

    publishForAdvantageScope();
  }

  private int moduleLocationsCount() {
    return drivetrain.getModuleLocations().length;
  }

  /** Streams the physics world to NetworkTables so AdvantageScope can draw it. */
  private void publishForAdvantageScope() {
    truePosePub.set(selfSim.getActualPoseInSimulationWorld());
    fuelPub.set(SimulatedArena.getInstance().getGamePiecesArrayByType(FUEL_TYPE));
  }

  /** The physics robot's true pose — the ground truth a real robot never gets to see. */
  public Pose2d getTruePose() {
    return selfSim.getActualPoseInSimulationWorld();
  }

  /** Teleport the physics robot. For test setup, not for robot code. */
  public void resetPose(Pose2d pose) {
    selfSim.setSimulationWorldPose(pose);
    selfSim.resetOdometry(pose);
    swerve.setSimPose(pose);
  }

  /** The physics modules. Exposed for tests and diagnostics. */
  public SwerveModuleSimulation[] getModules() {
    return driveSim.getModules();
  }
}
