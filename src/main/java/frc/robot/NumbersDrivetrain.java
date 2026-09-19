package frc.robot;

import static org.wpilib.units.Units.MetersPerSecond;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import frc.lib.catalyst.hardware.CANRegistry;
import frc.lib.catalyst.identity.DeviceRoster;
import frc.lib.catalyst.subsystems.swerve.SwerveSubsystem;

/**
 * Numbers' drivetrain: the hand-written {@link TunerConstants}, built by Phoenix, wrapped by
 * Catalyst.
 *
 * <p>This adds what the constants file does not know about: the Catalyst wrapper, the CAN plan (so
 * an id collision is a boot-time exception rather than a field-side mystery) and the device roster
 * (so Console's header strip can say how many of the eight motors answer). Catalyst's own motor
 * wrapper does both for itself; Phoenix's swerve owns these devices, so it is done here on their
 * behalf. Not the Pigeon: {@code CatalystGyro} claims its own id, and a second claim is a
 * {@code CANConflictException} - the registry doing its job (found on Catalyst X1 by deploying).
 */
public final class NumbersDrivetrain {
  private NumbersDrivetrain() {}

  /** The names the roster and the CAN plan use, in Phoenix's module order. */
  static final String[] MODULE_NAMES = {"FrontLeft", "FrontRight", "BackLeft", "BackRight"};
  static final int[] DRIVE_IDS = {
    Constants.Drivetrain.FL_DRIVE, Constants.Drivetrain.FR_DRIVE,
    Constants.Drivetrain.BL_DRIVE, Constants.Drivetrain.BR_DRIVE
  };
  static final int[] STEER_IDS = {
    Constants.Drivetrain.FL_STEER, Constants.Drivetrain.FR_STEER,
    Constants.Drivetrain.BL_STEER, Constants.Drivetrain.BR_STEER
  };
  static final int[] ENCODER_IDS = {
    Constants.Drivetrain.FL_ENCODER, Constants.Drivetrain.FR_ENCODER,
    Constants.Drivetrain.BL_ENCODER, Constants.Drivetrain.BR_ENCODER
  };

  /** 581's heading-snap gains; Catalyst's shared heading PID defaults to 5.0. */
  static final double HEADING_KP = 7.5;

  /** The Phoenix drivetrain, built once, after the CAN plan has been checked for collisions. */
  public static SwerveDrivetrain<TalonFX, TalonFX, CANcoder> createDrivetrain() {
    registerDevices();
    return TunerConstants.createDrivetrain();
  }

  /**
   * Catalyst's swerve on top of the Phoenix drivetrain. No PathPlanner configuration: 581's autos
   * run on their own path follower, and PathPlanner without its deployed settings file raises a
   * standing error alert.
   */
  public static SwerveSubsystem createSubsystem(SwerveDrivetrain<TalonFX, TalonFX, CANcoder> drivetrain) {
    SwerveSubsystem drive =
        new SwerveSubsystem(drivetrain, TunerConstants.kSpeedAt12Volts.in(MetersPerSecond), null);
    drive.setHeadingPIDGains(HEADING_KP, 0.0, 0.0);
    // The roster probes go through the drivetrain's own device objects, so they answer for the
    // motors Phoenix actually talks to.
    for (int i = 0; i < MODULE_NAMES.length; i++) {
      var module = drivetrain.getModule(i);
      DeviceRoster.registerMotor(MODULE_NAMES[i] + "Drive", Constants.DRIVETRAIN_BUS, DRIVE_IDS[i],
          module.getDriveMotor()::isConnected);
      DeviceRoster.registerMotor(MODULE_NAMES[i] + "Steer", Constants.DRIVETRAIN_BUS, STEER_IDS[i],
          module.getSteerMotor()::isConnected);
    }
    return drive;
  }

  /** The drivetrain's share of the CAN plan: every module's drive, steer and encoder. */
  static void registerDevices() {
    String bus = Constants.DRIVETRAIN_BUS;
    for (int i = 0; i < MODULE_NAMES.length; i++) {
      CANRegistry.register(MODULE_NAMES[i] + "Drive", DRIVE_IDS[i], bus,
          "TalonFX (" + Constants.Chassis.DRIVE_MOTOR + ")");
      CANRegistry.register(MODULE_NAMES[i] + "Steer", STEER_IDS[i], bus,
          "TalonFX (" + Constants.Chassis.STEER_MOTOR + ")");
      CANRegistry.register(MODULE_NAMES[i] + "Encoder", ENCODER_IDS[i], bus, "CANcoder");
    }
  }
}
