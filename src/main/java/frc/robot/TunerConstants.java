package frc.robot;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.hardware.*;
import com.ctre.phoenix6.signals.*;
import com.ctre.phoenix6.swerve.*;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.*;
import frc.robot.Placeholders.Kind;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.units.measure.*;

/**
 * Numbers' swerve constants, written by hand in Tuner X's shape.
 *
 * <p><b>Tuner X cannot generate these on this stack.</b> Its swerve project generator does not
 * support Phoenix 26.50.0-alpha-1, the Phoenix Systemcore needs (wpilibsuite/SystemCoreTesting,
 * CTR-Phoenix.md), so this file is written by hand in the generator's layout and every number that
 * belongs to Numbers rather than to the module design is a {@code calibration(...)} or a stored
 * measurement, flagged until measured on the robot (docs/BRING_UP.md):
 *
 * <ul>
 *   <li><b>Encoder offsets</b> - the Zero wheels here mode measures them and stores them on the
 *       robot; until then every wheel is a placeholder and the robot will not move its drivetrain.
 *   <li><b>Drive ratio and coupling ratio</b> - which WCP ratio kit and pinion Numbers' modules
 *       carry is not known. The wheel setup measures both by hand (Setup/Modules/*), and the kit
 *       table below turns them back into a kit and a pinion.
 *   <li><b>Wheel radius</b> - the Wheel radius calibration mode measures it on carpet.
 *   <li><b>Slip current</b> - the Slip current mode measures it against a wall.
 * </ul>
 *
 * <p>The modules are WCP <b>Swerve X2c</b>, the compact-mount X2: steer 12.1:1 and 4 in wheels,
 * and the X2's ratio kits. X2c-specific numbers are not published, which is why the ratios are
 * measured rather than trusted. Drive motors are Kraken X60s and steer motors Kraken X44s - both run
 * Talon FX firmware, so both are {@code TalonFX} here - all Phoenix Pro licensed, which is what
 * makes {@code FusedCANcoder} available. Gains and inversions are 581's Tuner X output for the same
 * module family, as starting points.
 *
 * <p>Nothing here names a CAN id or a bus: those are the wiring plan in {@link Constants}, the one
 * place they live.
 */
@SuppressWarnings({"ConstantNaming", "InconsistentCapitalization"})
public class TunerConstants {
  // Both sets of gains need to be tuned to your individual robot. 581's, for these modules.

  // The steer motor uses any SwerveModule.SteerRequestType control request with the
  // output type specified by SwerveModuleConstants.SteerMotorClosedLoopOutput
  private static final Slot0Configs steerGains =
      new Slot0Configs()
          .withKP(200)
          .withKI(0)
          .withKD(0.5)
          .withKS(0.1)
          .withKV(1.16)
          .withKA(0)
          .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign);
  // When using closed-loop control, the drive motor uses the control
  // output type specified by SwerveModuleConstants.DriveMotorClosedLoopOutput
  private static final Slot0Configs driveGains =
      new Slot0Configs().withKP(0.25).withKI(0).withKD(0).withKS(0.2).withKV(0.124);

  // The closed-loop output type to use for the steer motors;
  // This affects the PID/FF gains for the steer motors
  private static final ClosedLoopOutputType kSteerClosedLoopOutput = ClosedLoopOutputType.Voltage;
  // The closed-loop output type to use for the drive motors;
  // This affects the PID/FF gains for the drive motors
  private static final ClosedLoopOutputType kDriveClosedLoopOutput = ClosedLoopOutputType.Voltage;

  // Kraken X60 (drive) and Kraken X44 (steer) both run Talon FX firmware.
  private static final DriveMotorArrangement kDriveMotorType =
      DriveMotorArrangement.TalonFX_Integrated;
  private static final SteerMotorArrangement kSteerMotorType =
      SteerMotorArrangement.TalonFX_Integrated;

  // Fused: the steer Talon fuses the CANcoder with its own rotor. Needs Phoenix Pro on each steer
  // motor, which Numbers has. (The 2027 alpha REJECTS a Pro feature on an unlicensed device rather
  // than falling back, as Catalyst X1's Falcons found - if a steer motor ever loses its license,
  // this becomes RemoteCANcoder.)
  private static final SteerFeedbackType kSteerFeedbackType = SteerFeedbackType.FusedCANcoder;

  // The stator current at which the wheels start to slip. Still not a measurement: the Slip
  // current mode measures it against a wall and prints the line to put here. Thomas chose 80 A
  // over Tuner X's 120 A default on 2026-10-30, after the match log browned out under drive load.
  private static final Current kSlipCurrent =
      Amps.of(Constants.placeholder("TunerConstants.SLIP_CURRENT_A", 80.0));

  /**
   * What the robot currently believes the slip current is, in amps.
   *
   * <p>Exists so the field-day campaign can report the value it is about to replace. Reading it rather
   * than hardcoding 120 matters: once a calibration has written a real number, a campaign that still
   * printed the placeholder would be describing a robot from before the last field day.
   */
  public static double slipCurrentAmps() {
    return kSlipCurrent.in(Amps);
  }

  /** What the robot currently believes one wheel's radius is, in metres. */
  public static double wheelRadiusMeters() {
    return kWheelRadius.in(org.wpilib.units.Units.Meters);
  }

  // Initial configs for the drive and steer motors and the azimuth encoder; these cannot be null.
  // Some configs will be overwritten; check the `with*InitialConfigs()` API documentation.
  private static final TalonFXConfiguration driveInitialConfigs =
      new TalonFXConfiguration()
          .withCurrentLimits(new CurrentLimitsConfigs().withSupplyCurrentLimit(Amps.of(40)));
  private static final TalonFXConfiguration steerInitialConfigs =
      new TalonFXConfiguration()
          .withCurrentLimits(
              new CurrentLimitsConfigs()
                  // Swerve azimuth does not require much torque output, so we can set a relatively
                  // low stator current limit to help avoid brownouts without impacting performance.
                  .withStatorCurrentLimit(Amps.of(60))
                  .withStatorCurrentLimitEnable(true))
          // Cruise velocity is only used when MotionMagicExpo SteerRequestType is active (X
          // swerve). Normal driving uses Position SteerRequestType and is unaffected.
          .withMotionMagic(new MotionMagicConfigs().withMotionMagicCruiseVelocity(0.5));
  private static final CANcoderConfiguration encoderInitialConfigs = new CANcoderConfiguration();
  // Numbers' confirmed forward-facing Pigeon X arrow defines yaw zero. Heading resets do not
  // repair an incorrect mount frame: pitch, roll and acceleration axes also depend on it.
  private static final Pigeon2Configuration pigeonConfigs =
      new Pigeon2Configuration()
          .withMountPose(
              new MountPoseConfigs()
                  .withMountPosePitch(0)
                  .withMountPoseRoll(0)
                  .withMountPoseYaw(Constants.Chassis.PIGEON_MOUNT_YAW_DEG));

  // CAN bus that the devices are located on; all swerve devices must share the same CAN bus.
  // Constants.DRIVETRAIN_BUS: the CANivore, or any can_sN.
  public static final CANBus kCANBus = Constants.phoenixBus(Constants.DRIVETRAIN_BUS);

  // ------------------------------------------------------------------ ratios
  //
  // WCP Swerve X2 ratio kits, drive ratio as published (two decimals), by pinion 10T / 11T / 12T:
  //
  //   X1 set  7.67 / 6.98 / 6.39        X3 set  6.48 / 5.89 / 5.40
  //   X2 set  6.82 / 6.20 / 5.68        X4 set  5.67 / 5.15 / 4.73
  //
  // Coupling = 54 / pinion teeth: 5.40 / 4.91 / 4.50. So a measured coupling ratio names the
  // pinion, and the measured drive ratio then names the kit.
  //
  // The default is 581's: BOTH of their bots run the X1 set with a 10T pinion - kDriveGearRatio
  // 7.673684210526316 (= 5.4 * 27/19) and kCoupleRatio 5.4 in CompTunerConstants and
  // PracticeTunerConstants alike (team581/offseason-2026, comp-bot/.../generated), and their comp
  // bot's 4.02 m/s at 12 V is exactly an X60's FOC free speed through 7.67:1 on a 4 in wheel.
  // Numbers copies 581's robot, so that is the best prior; Catalyst X1's X2i, for comparison, runs
  // the X3 set with an 11T (5.89, 4.91). Measured on Numbers, these stop being calibration(...).

  /** Free speed of a Kraken X60 under FOC at 12 V, rpm (WCP). The speed at 12 V is worked from it. */
  static final double KRAKEN_X60_FOC_FREE_RPM = 5800.0;

  /** Every 1 rotation of the azimuth results in kCoupleRatio drive motor turns. 54 / 10T. */
  private static final double kCoupleRatio = 5.4;

  /** Drive motor turns per wheel turn: 7.67, the X1 set with a 10T pinion. Given by the team, 2026-10-06. */
  private static final double kDriveGearRatio = 7.673684210526316;

  /** Published for every X2 variant; the wheel setup measures it too, as a check. */
  private static final double kSteerGearRatio = 12.1;

  /**
   * Thomas confirmed the competition tread wheels are fitted, nominal radius 2 in (2026-10-09).
   * This is the nominal size, not a measured loaded rolling radius; verify on carpet tomorrow.
   */
  public static final Distance kWheelRadius =
      Inches.of(2.0); // competition tread wheels, nominal radius confirmed by Thomas 2026-10-09

  // Theoretical free speed (m/s) at 12 V applied output, from the X60's FOC free speed through the
  // drive ratio to the wheel - so it follows the two placeholders it is made from.
  public static final LinearVelocity kSpeedAt12Volts =
      MetersPerSecond.of(
          KRAKEN_X60_FOC_FREE_RPM / 60.0 / kDriveGearRatio * 2.0 * Math.PI * kWheelRadius.in(Meters));

  // Inversions, from 581's Tuner X output for these modules. Left drive not inverted on both of
  // their bots; the RIGHT side disagrees between them - true on the practice bot, false on the comp
  // bot. This keeps the practice bot's true, and the Wheel directions mode (on blocks: every wheel
  // must roll forward) decides for Numbers. Steer motors inverted and encoders not, on both; the
  // wheel setup's steer-sense check (Setup/ModuleCheck/<module>/SteerSense) says whether Numbers
  // agrees.
  private static final boolean kInvertLeftSide = false;
  private static final boolean kInvertRightSide = true;
  private static final boolean kSteerMotorInverted = true;
  private static final boolean kEncoderInverted = false;

  // These are only used for simulation
  private static final MomentOfInertia kSteerInertia = KilogramSquareMeters.of(0.0005);
  // Simulation only: the wheel model must accelerate its share of the measured chassis mass.
  // Phoenix's independent wheel plants otherwise represent just 1.55 kg across all four wheels;
  // with our unchanged velocity gains that unloaded plant is unstable at the 5 ms sim cadence.
  // J = wheel inertia + (robot mass / module count) * radius^2, at the wheel/output shaft.
  // This approximates translational load; Phoenix still has no coupled chassis/slip/contact model.
  private static final MomentOfInertia kDriveInertia = KilogramSquareMeters.of(
      driveInertiaKgM2(org.wpilib.framework.RobotBase.isSimulation()));

  /** Retain the real native configuration; only the desktop plant receives reflected chassis load. */
  static double driveInertiaKgM2(boolean simulation) {
    double wheelInertia = 0.001;
    return simulation
        ? wheelInertia + Constants.Chassis.MASS_KG / 4.0 * Math.pow(kWheelRadius.in(Meters), 2)
        : wheelInertia;
  }
  // Simulated voltage necessary to overcome friction
  private static final Voltage kSteerFrictionVoltage = Volts.of(0.3);
  private static final Voltage kDriveFrictionVoltage = Volts.of(0.2);

  public static final SwerveDrivetrainConstants DrivetrainConstants =
      new SwerveDrivetrainConstants()
          .withNetwork(kCANBus)
          .withPigeon2Id(Constants.Drivetrain.PIGEON)
          .withPigeon2Configs(pigeonConfigs);

  private static final SwerveModuleConstantsFactory<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      ConstantCreator =
          new SwerveModuleConstantsFactory<
                  TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>()
              .withDriveMotorGearRatio(kDriveGearRatio)
              .withSteerMotorGearRatio(kSteerGearRatio)
              .withCouplingGearRatio(kCoupleRatio)
              .withWheelRadius(kWheelRadius)
              .withSteerMotorGains(steerGains)
              .withDriveMotorGains(driveGains)
              .withSteerMotorClosedLoopOutput(kSteerClosedLoopOutput)
              .withDriveMotorClosedLoopOutput(kDriveClosedLoopOutput)
              .withSlipCurrent(kSlipCurrent)
              .withSpeedAt12Volts(kSpeedAt12Volts)
              .withDriveMotorType(kDriveMotorType)
              .withSteerMotorType(kSteerMotorType)
              .withFeedbackSource(kSteerFeedbackType)
              .withDriveMotorInitialConfigs(driveInitialConfigs)
              .withSteerMotorInitialConfigs(steerInitialConfigs)
              .withEncoderInitialConfigs(encoderInitialConfigs)
              .withSteerInertia(kSteerInertia)
              .withDriveInertia(kDriveInertia)
              .withSteerFrictionVoltage(kSteerFrictionVoltage)
              .withDriveFrictionVoltage(kDriveFrictionVoltage);

  // ------------------------------------------------------------------ the four modules
  //
  // Encoder offsets are measured on the robot: wheels lined up forward by hand, bevel gears facing
  // inside (toward the robot's centreline: how Numbers was zeroed on 2026-10-06, and the wheel
  // directions passed that way with the inversions below), then the Zero wheels here mode reads each CANcoder, writes the magnet offset
  // that makes it read zero, and stores it in /home/systemcore/numbers-setup.properties. The 0.0
  // here is only the fallback for a robot that has never been zeroed - and a robot in that state
  // will not drive (DriveGuard).
  private static final double X = Constants.Chassis.MODULE_X_IN;
  private static final double Y = Constants.Chassis.MODULE_Y_IN;

  public static final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      FrontLeft = module(Constants.Drivetrain.FL_STEER, Constants.Drivetrain.FL_DRIVE,
          Constants.Drivetrain.FL_ENCODER, "FL_OFFSET_ROT", X, Y, kInvertLeftSide);
  public static final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      FrontRight = module(Constants.Drivetrain.FR_STEER, Constants.Drivetrain.FR_DRIVE,
          Constants.Drivetrain.FR_ENCODER, "FR_OFFSET_ROT", X, -Y, kInvertRightSide);
  public static final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      BackLeft = module(Constants.Drivetrain.BL_STEER, Constants.Drivetrain.BL_DRIVE,
          Constants.Drivetrain.BL_ENCODER, "BL_OFFSET_ROT", -X, Y, kInvertLeftSide);
  public static final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      BackRight = module(Constants.Drivetrain.BR_STEER, Constants.Drivetrain.BR_DRIVE,
          Constants.Drivetrain.BR_ENCODER, "BR_OFFSET_ROT", -X, -Y, kInvertRightSide);

  /** The stored-offset keys, in Phoenix's module order - what Zero wheels writes. */
  static final String[] OFFSET_KEYS = {"FL_OFFSET_ROT", "FR_OFFSET_ROT", "BL_OFFSET_ROT", "BR_OFFSET_ROT"};

  private static SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      module(int steerId, int driveId, int encoderId, String offsetKey, double xIn, double yIn,
          boolean driveInverted) {
    return ConstantCreator.createModuleConstants(
        steerId,
        driveId,
        encoderId,
        Rotations.of(Constants.stored(Kind.WHEEL_ZERO, offsetKey, 0.0)),
        Inches.of(xIn),
        Inches.of(yIn),
        driveInverted,
        kSteerMotorInverted,
        kEncoderInverted);
  }

  /** The drivetrain, built once, for the Catalyst wrapper in NumbersDrivetrain. */
  public static TunerSwerveDrivetrain createDrivetrain() {
    return new TunerSwerveDrivetrain(DrivetrainConstants, FrontLeft, FrontRight, BackLeft, BackRight);
  }

  /** Swerve Drive class utilizing CTR Electronics' Phoenix 6 API with the selected device types. */
  public static class TunerSwerveDrivetrain extends SwerveDrivetrain<TalonFX, TalonFX, CANcoder> {
    /**
     * Constructs a CTRE SwerveDrivetrain using the specified constants.
     *
     * <p>This constructs the underlying hardware devices, so users should not construct the devices
     * themselves. If they need the devices, they can access them through getters in the classes.
     *
     * <p>No Phoenix sim thread here: Catalyst's SwerveSubsystem steps Phoenix's simulation itself,
     * from its first periodic, unless an external physics engine has taken over first.
     *
     * @param drivetrainConstants Drivetrain-wide constants for the swerve drive
     * @param modules Constants for each specific module
     */
    public TunerSwerveDrivetrain(
        SwerveDrivetrainConstants drivetrainConstants, SwerveModuleConstants<?, ?, ?>... modules) {
      super(TalonFX::new, TalonFX::new, CANcoder::new, drivetrainConstants, modules);
    }

    /**
     * Constructs a CTRE SwerveDrivetrain using the specified constants.
     *
     * @param drivetrainConstants Drivetrain-wide constants for the swerve drive
     * @param odometryUpdateFrequency The frequency to run the odometry loop. If unspecified or set
     *     to 0 Hz, this is 250 Hz on CAN FD, and 100 Hz on CAN 2.0.
     * @param modules Constants for each specific module
     */
    public TunerSwerveDrivetrain(
        SwerveDrivetrainConstants drivetrainConstants,
        double odometryUpdateFrequency,
        SwerveModuleConstants<?, ?, ?>... modules) {
      super(
          TalonFX::new,
          TalonFX::new,
          CANcoder::new,
          drivetrainConstants,
          odometryUpdateFrequency,
          modules);
    }

    /**
     * Constructs a CTRE SwerveDrivetrain using the specified constants.
     *
     * @param drivetrainConstants Drivetrain-wide constants for the swerve drive
     * @param odometryUpdateFrequency The frequency to run the odometry loop. If unspecified or set
     *     to 0 Hz, this is 250 Hz on CAN FD, and 100 Hz on CAN 2.0.
     * @param odometryStandardDeviation The standard deviation for odometry calculation in the form
     *     [x, y, theta]^T, with units in meters and radians
     * @param visionStandardDeviation The standard deviation for vision calculation in the form [x,
     *     y, theta]^T, with units in meters and radians
     * @param modules Constants for each specific module
     */
    public TunerSwerveDrivetrain(
        SwerveDrivetrainConstants drivetrainConstants,
        double odometryUpdateFrequency,
        Matrix<N3, N1> odometryStandardDeviation,
        Matrix<N3, N1> visionStandardDeviation,
        SwerveModuleConstants<?, ?, ?>... modules) {
      super(
          TalonFX::new,
          TalonFX::new,
          CANcoder::new,
          drivetrainConstants,
          odometryUpdateFrequency,
          odometryStandardDeviation,
          visionStandardDeviation,
          modules);
    }
  }
}
