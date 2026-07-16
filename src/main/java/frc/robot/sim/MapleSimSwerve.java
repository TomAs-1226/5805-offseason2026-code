package frc.robot.sim;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotController;
import frc.lib.catalyst.subsystems.swerve.SwerveSubsystem;
import frc.robot.generated.TunerConstants;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.COTS;
import org.ironmaple.simulation.drivesims.GyroSimulation;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.drivesims.SwerveModuleSimulation;
import org.ironmaple.simulation.drivesims.configs.DriveTrainSimulationConfig;
import org.ironmaple.simulation.motorsims.SimulatedMotorController;

/**
 * Runs the drivetrain inside maple-sim's physics world instead of Phoenix's built-in simulation.
 *
 * <p>Phoenix's own sim is kinematic: tell a wheel to spin and it spins, forever, through walls.
 * maple-sim runs real physics — mass, wheel friction, slip, and collisions with the field — so the
 * robot behaves like an object rather than a diagram. This is the setup Catalyst's {@code
 * docs/advanced/simulation.md} refers to as {@code /* maple-sim setup *}{@code /}.
 *
 * <h2>Why this class has to exist</h2>
 *
 * maple-sim ships no CTRE integration — there is not a single Phoenix class in its jar. It hands
 * you {@link SimulatedMotorController} and expects you to bridge your own motors. Catalyst, for its
 * part, owns the CTRE drivetrain privately and exposes only {@link SwerveSubsystem#setSimPose} — a
 * pose-in seam, with no matching way to get commanded speeds out. So the two ends are wired
 * together here:
 *
 * <ol>
 *   <li>Each module's drive and steer {@link TalonFX} is bridged to a maple-sim motor. Every
 *       physics sub-tick, the bridge reads the voltage Phoenix wants to apply and hands it to
 *       maple-sim, then writes maple-sim's resulting rotor position and velocity back into the
 *       TalonFX's sim state. Phoenix's closed-loop control and odometry therefore run against
 *       physics-derived encoder values and never know the difference.
 *   <li>The Pigeon 2's sim state is driven from maple-sim's gyro, so heading comes from the same
 *       physics.
 *   <li>{@link SwerveSubsystem#setSimPose} pins Catalyst's estimator to the physics pose.
 * </ol>
 *
 * <h2>Do not run this alongside Phoenix's sim thread</h2>
 *
 * {@code TunerConstants.TunerSwerveDrivetrain} must not also be calling {@code updateSimState()} —
 * both would be writing the same rotor positions every tick and fighting. That sim thread is
 * removed while this class is in use.
 *
 * <p>Simulation only. Constructing this on a real robot throws.
 */
public class MapleSimSwerve {
  /**
   * Robot mass including bumpers and battery.
   *
   * <p>TODO(5805): a guess, in the normal range for a competition swerve bot. Weigh ours. Mass
   * drives acceleration and how the robot behaves in a collision, so a bad number makes the physics
   * plausible-looking but wrong.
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
   * Voltage needed just to overcome friction and start moving. Taken from the same values Tuner X
   * put in TunerConstants for Phoenix's own sim ({@code kDriveFrictionVoltage} / {@code
   * kSteerFrictionVoltage}), which are private there, so they are repeated rather than imported.
   */
  private static final double FRICTION_VOLTAGE_DRIVE = 0.2;

  private static final double FRICTION_VOLTAGE_STEER = 0.3;

  /**
   * Rotational inertia of a module's steering assembly, in kg·m².
   *
   * <p>Do <b>not</b> use {@code TunerConstants.FrontLeft.SteerInertia} here. Tuner X emits 0.0005
   * for that, which is a tuning knob for Phoenix's own simplified sim rather than a physical
   * measurement — maple-sim's presets all use 0.03, sixty times larger. Feeding Phoenix's number to
   * a real physics engine makes the steering accelerate ~60x too hard, and with the steer kP of 200
   * the loop diverges: current runs away to 1e15 A and beyond within a few ticks, the simulated
   * battery browns out, the drive motors get nothing, and the robot sits there twitching.
   *
   * <p>0.03 is maple-sim's value for a comparable COTS module.
   */
  private static final double STEER_MOI_KG_M2 = 0.03;

  private final SwerveDriveSimulation driveSim;
  private final SwerveSubsystem swerve;

  public MapleSimSwerve(SwerveSubsystem swerve, TunerConstants.TunerSwerveDrivetrain drivetrain) {
    if (!edu.wpi.first.wpilibj.RobotBase.isSimulation()) {
      throw new IllegalStateException("MapleSimSwerve is simulation-only");
    }
    this.swerve = swerve;

    // Module corner positions, taken from the same constants Phoenix uses, so the two agree.
    Translation2d[] moduleLocations = drivetrain.getModuleLocations();

    // Built from TunerConstants directly rather than a COTS preset. The presets take a gearing
    // *index* and would quietly disagree with whatever Tuner X actually generated; these are the
    // real numbers, so the physics matches the drivetrain Phoenix is controlling.
    var m = TunerConstants.FrontLeft;
    var moduleConfig =
        new org.ironmaple.simulation.drivesims.configs.SwerveModuleSimulationConfig(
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

    driveSim = new SwerveDriveSimulation(config, new Pose2d());
    SimulatedArena.getInstance().addDriveTrainSimulation(driveSim);

    // Per-module constants — each module has its own inversions and, crucially, its own CANcoder
    // magnet offset. Using FrontLeft's for all four leaves three modules steering to the wrong
    // angle.
    var moduleConstants =
        new com.ctre.phoenix6.swerve.SwerveModuleConstants<?, ?, ?>[] {
          TunerConstants.FrontLeft,
          TunerConstants.FrontRight,
          TunerConstants.BackLeft,
          TunerConstants.BackRight
        };

    SwerveModuleSimulation[] modules = driveSim.getModules();
    for (int i = 0; i < modules.length; i++) {
      var ctreModule = drivetrain.getModule(i);
      var mc = moduleConstants[i];
      modules[i].useDriveMotorController(
          new TalonFXBridge(ctreModule.getDriveMotor(), mc.DriveMotorInverted, null, 0.0));
      // The steer motor also carries the CANcoder. Steer closed-loop feedback is FusedCANcoder, so
      // the CANcoder has to move too — see TalonFXBridge.
      modules[i].useSteerMotorController(
          new TalonFXBridge(
              ctreModule.getSteerMotor(),
              mc.SteerMotorInverted,
              ctreModule.getEncoder(),
              mc.EncoderOffset));
    }

    gyroSim = driveSim.getGyroSimulation();
    pigeonSim = drivetrain.getPigeon2().getSimState();
  }

  private final GyroSimulation gyroSim;
  private final com.ctre.phoenix6.sim.Pigeon2SimState pigeonSim;

  /**
   * maple-sim's name for the 2026 game piece. Getting this wrong is silent — you just get an empty
   * array and an empty field in AdvantageScope.
   */
  private static final String FUEL_TYPE = "Fuel";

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

  /** Call once per {@code simulationPeriodic()}. Steps physics, then syncs Catalyst to it. */
  public void update() {
    SimulatedArena.getInstance().simulationPeriodic();

    pigeonSim.setSupplyVoltage(RobotController.getBatteryVoltage());
    pigeonSim.setRawYaw(gyroSim.getGyroReading().getDegrees());
    pigeonSim.setAngularVelocityZ(gyroSim.getMeasuredAngularVelocity().in(RadiansPerSecond));

    // Pin Catalyst's estimator to the physics truth. Without this, Catalyst's odometry drifts from
    // the simulated world on every wheel slip — which is exactly what maple-sim is modelling.
    swerve.setSimPose(driveSim.getSimulatedDriveTrainPose());

    publishForAdvantageScope();
  }

  /**
   * Streams the physics world to NetworkTables so AdvantageScope can draw it. See
   * docs/SIMULATION.md for which keys to add.
   */
  private void publishForAdvantageScope() {
    truePosePub.set(driveSim.getSimulatedDriveTrainPose());

    // Every fuel ball currently on the field, as maple-sim sees it. Publishing the array straight
    // through rather than via SimGamePieces: that class is built for tracking pieces by id, and
    // here the arena already hands us exactly the Pose3d[] AdvantageScope wants.
    fuelPub.set(SimulatedArena.getInstance().getGamePiecesArrayByType(FUEL_TYPE));
  }

  /** The physics robot's true pose — the ground truth a real robot never gets to see. */
  public Pose2d getTruePose() {
    return driveSim.getSimulatedDriveTrainPose();
  }

  /** The physics modules. Exposed for tests and diagnostics. */
  public SwerveModuleSimulation[] getModules() {
    return driveSim.getModules();
  }

  /** Teleport the physics robot. For test setup, not for robot code. */
  public void resetPose(Pose2d pose) {
    driveSim.setSimulationWorldPose(pose);
  }

  /**
   * Ties one {@link TalonFX} — and, for steer, its CANcoder — to one maple-sim motor.
   *
   * <p>maple-sim calls {@link #updateControlSignal} each physics sub-tick with where the mechanism
   * actually is. The bridge pushes that into the Phoenix sim states so Phoenix's PID and odometry
   * see physics-derived sensor values, then returns whatever voltage Phoenix decided to apply so
   * maple-sim can integrate it forward.
   *
   * <p><b>The CANcoder is not optional.</b> The steer loop's feedback source is {@code
   * FusedCANcoder}, so if only the TalonFX rotor is updated, the CANcoder sits frozen at its
   * offset, the steer PID (kP = 200) never sees the module turn, winds up to full output, and the
   * simulated battery browns out — which starves the drive motors and leaves the robot twitching in
   * place. That failure looks nothing like its cause, so: if it steers, feed the CANcoder.
   */
  private static final class TalonFXBridge implements SimulatedMotorController {
    private final TalonFXSimState simState;
    private final com.ctre.phoenix6.sim.CANcoderSimState encoderSimState;
    private final double encoderOffsetRotations;

    private TalonFXBridge(
        TalonFX motor,
        boolean inverted,
        com.ctre.phoenix6.hardware.CANcoder encoder,
        double encoderOffsetRotations) {
      this.simState = motor.getSimState();
      this.encoderOffsetRotations = encoderOffsetRotations;
      // Phoenix reports rotor position in the motor's own frame; maple-sim works in the
      // mechanism's. If the motor is inverted, the two disagree by a sign and the module will
      // fight itself — the wheel drives one way while the encoder insists it went the other.
      this.simState.Orientation =
          inverted
              ? com.ctre.phoenix6.sim.ChassisReference.Clockwise_Positive
              : com.ctre.phoenix6.sim.ChassisReference.CounterClockwise_Positive;

      this.encoderSimState = encoder == null ? null : encoder.getSimState();
      if (this.encoderSimState != null) {
        // The magnet offset is applied on top of whatever raw value is written here, so it has to
        // be cancelled out or the reported angle is wrong by exactly that offset.
        this.encoderSimState.Orientation = com.ctre.phoenix6.sim.ChassisReference.CounterClockwise_Positive;
      }
    }

    @Override
    public Voltage updateControlSignal(
        Angle mechanismAngle,
        AngularVelocity mechanismVelocity,
        Angle encoderAngle,
        AngularVelocity encoderVelocity) {
      simState.setRawRotorPosition(encoderAngle);
      simState.setRotorVelocity(encoderVelocity);
      simState.setSupplyVoltage(RobotController.getBatteryVoltage());

      if (encoderSimState != null) {
        // mechanismAngle is the module's actual facing, which is what we want Phoenix to read.
        // But Phoenix reports position = raw + MagnetOffset, so writing the facing straight into
        // raw makes Phoenix believe the module sits MagnetOffset away from where it is (79.5 deg,
        // for this robot). It then steers to cancel an error that does not exist and the wheels end
        // up pointing somewhere else entirely. Subtracting the offset here cancels the one Phoenix
        // is about to add.
        encoderSimState.setSupplyVoltage(RobotController.getBatteryVoltage());
        encoderSimState.setRawPosition(
            mechanismAngle.minus(edu.wpi.first.units.Units.Rotations.of(encoderOffsetRotations)));
        encoderSimState.setVelocity(mechanismVelocity);
      }

      return simState.getMotorVoltageMeasure();
    }
  }
}
