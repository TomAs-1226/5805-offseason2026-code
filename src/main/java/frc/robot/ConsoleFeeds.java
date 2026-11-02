package frc.robot;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import frc.lib.catalyst.hardware.CANBusHealth;
import frc.lib.catalyst.logging.CatalystLog;
import frc.lib.catalyst.util.AutoSelector;
import frc.lib.catalyst.subsystems.swerve.SwerveSubsystem;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.networktables.IntegerPublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;

/**
 * The parts of Catalyst Console's contract with a robot that nothing else on Numbers publishes, each
 * from data the robot really has - ported from Catalyst X1. Everything else the Console reads - pose,
 * chassis and module velocities, Physics
 * Core, loop time, brownout, alerts, device roster, vision health, the auto start check, the planned
 * path, aim, the spec sheet - already comes from Catalyst or from Numbers' own publishers.
 *
 * <p>Every loop, from {@link Numbers#periodic()}:
 *
 * <ul>
 *   <li>{@code /FMSInfo/FMSControlData} and {@code /FMSInfo/GameSpecificMessage}. WPILib 2027 replaced
 *       both - the control word is now a struct on {@code /DriverStation/ControlWord} and the game message is
 *       {@code /DriverStation/GameData} - and the Console still reads the 2026 keys, so without these it never
 *       learns the robot is enabled. Same bits as 2026: enabled 1, autonomous 2, test 4 (2027's
 *       Utility, which replaced Test), e-stop 8, FMS attached 16, DS attached 32. Remove these once the
 *       Console reads the 2027 keys.
 *   <li>{@code /Catalyst/Match/TimeLeft}: the Driver Station's match time. WPILib reports -1 outside a
 *       practice or FMS match; that goes out as NaN, which the Console reads as no clock, rather than
 *       as a clock stopped at 0:00.
 *   <li>{@code /Catalyst/Drive/<Module>/Velocity}: each drive Kraken's speed, rotations per second, as
 *       the TalonFX measures it (Phoenix's swerve sets the drive motor's mechanism ratio to 1, so this
 *       is the rotor). A magnitude, as the Console's drive gauge reads it; NaN while a motor is not
 *       answering.
 *   <li>{@code /Catalyst/Drive/ModuleVelocities}: [angle rad, speed m/s] per module, front-left,
 *       front-right, back-left, back-right - the order the Console's swerve tile draws.
 * </ul>
 *
 * <p>Five times a second, because the read can block for a millisecond: {@code /Catalyst/CAN/Health/}
 * through Catalyst's {@code CANBusHealth.publish()}, and {@code /Catalyst/Status/CanUtilization} - the
 * drivetrain bus, the CANivore ({@link Constants#DRIVETRAIN_BUS}), which carries the swerve.
 *
 * <p>The alpha-7 chooser is under {@code /Tunables/Auto Selector}. A bridge preserves the
 * Console and Tab paths at {@code /Auto Selector}, forwarding selection to its robust tune topic.
 */
final class ConsoleFeeds {

  /** The 2026 control-word bits, as the Console decodes them. */
  static final int ENABLED = 1;
  static final int AUTONOMOUS = 2;
  static final int TEST = 4;
  static final int ESTOP = 8;
  static final int FMS_ATTACHED = 16;
  static final int DS_ATTACHED = 32;

  /** CAN is read every tenth loop: five times a second at 50 Hz. */
  private static final int CAN_EVERY = 10;

  private final SwerveSubsystem drive;
  private final SwerveDrivetrain<TalonFX, TalonFX, CANcoder> drivetrain;
  private final IntegerPublisher controlData;
  private final StringPublisher gameMessage;
  private final AutoChooserBridge chooserBridge;
  private final double[] moduleVelocities = new double[8];
  private int loops = 0;

  ConsoleFeeds(SwerveSubsystem drive, SwerveDrivetrain<TalonFX, TalonFX, CANcoder> drivetrain, String chooserKey, AutoSelector selector) {
    this.drive = drive;
    this.drivetrain = drivetrain;
    NetworkTable fms = NetworkTableInstance.getDefault().getTable("FMSInfo");
    controlData = fms.getIntegerTopic("FMSControlData").publish();
    gameMessage = fms.getStringTopic("GameSpecificMessage").publish();
    chooserBridge = new AutoChooserBridge(NetworkTableInstance.getDefault(), chooserKey, selector);
  }

  /** The 2026 control word from the state it packs. */
  static int controlWord(boolean enabled, boolean autonomous, boolean utility, boolean eStopped,
      boolean fmsAttached, boolean dsAttached) {
    return (enabled ? ENABLED : 0) | (autonomous ? AUTONOMOUS : 0) | (utility ? TEST : 0)
        | (eStopped ? ESTOP : 0) | (fmsAttached ? FMS_ATTACHED : 0) | (dsAttached ? DS_ATTACHED : 0);
  }

  /** The match clock as the Console should read it: the Driver Station's time, or NaN when it has none. */
  static double matchTime(double driverStationSeconds) {
    return Double.isFinite(driverStationSeconds) && driverStationSeconds >= 0 ? driverStationSeconds : Double.NaN;
  }

  void update() {
    chooserBridge.update();
    controlData.set(controlWord(RobotState.isEnabled(), RobotState.isAutonomous(), RobotState.isUtility(),
        RobotState.isEStopped(), RobotState.isFMSAttached(), RobotState.isDSAttached()));
    gameMessage.set(MatchState.getGameData().orElse(""));
    CatalystLog.log("Match/TimeLeft", matchTime(MatchState.getMatchTime()));

    for (int i = 0; i < NumbersDrivetrain.MODULE_NAMES.length; i++) {
      StatusSignal<?> velocity = drivetrain.getModule(i).getDriveMotor().getVelocity();
      CatalystLog.log("Drive/" + NumbersDrivetrain.MODULE_NAMES[i] + "/Velocity",
          velocity.getStatus().isOK() ? Math.abs(velocity.getValueAsDouble()) : Double.NaN);
    }
    SwerveModuleVelocity[] modules = drive.getModuleVelocities();
    if (modules != null && modules.length * 2 == moduleVelocities.length) {
      for (int i = 0; i < modules.length; i++) {
        moduleVelocities[i * 2] = modules[i].angle.getRadians();
        moduleVelocities[i * 2 + 1] = modules[i].velocity;
      }
      CatalystLog.log("Drive/ModuleVelocities", moduleVelocities);
    }

    if (loops++ % CAN_EVERY == 0) {
      CANBusHealth.publish();
      CatalystLog.log("Status/CanUtilization", CANBusHealth.read(Constants.DRIVETRAIN_BUS)
          .filter(CANBusHealth.BusStatus::ok)
          .map(CANBusHealth.BusStatus::utilization)
          .orElse(Double.NaN));
    }

  }
}
