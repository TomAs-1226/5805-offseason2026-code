package frc.robot;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveRequest;
import frc.lib.catalyst.autonomy.SharedControl;
import frc.lib.catalyst.autonomy.VelocityLimiter;
import frc.lib.catalyst.command.CatalystCommand;
import frc.lib.catalyst.command.Commands;
import frc.lib.catalyst.hardware.CANRegistry;
import frc.lib.catalyst.hardware.CatalystGyro;
import frc.lib.catalyst.hardware.DualIMU;
import frc.lib.catalyst.hardware.SystemCoreIMU;
import frc.lib.catalyst.identity.DeviceRoster;
import frc.lib.catalyst.identity.RobotIdentity;
import frc.lib.catalyst.logging.CatalystLog;
import frc.lib.catalyst.logging.WpilogSink;
import frc.lib.catalyst.physics.PhysicsCore;
import frc.lib.catalyst.physics.constraints.PhysicsConstraints;
import frc.lib.catalyst.physics.model.RobotModel;
import frc.lib.catalyst.physics.model.StabilityModel;
import frc.lib.catalyst.physics.observation.PoseObservation;
import frc.lib.catalyst.subsystems.swerve.SwerveSubsystem;
import frc.lib.catalyst.subsystems.swerve.WheelRadiusCalibration;
import frc.lib.catalyst.subsystems.vision.VisionConfig;
import frc.lib.catalyst.subsystems.vision.VisionPoseSink;
import frc.lib.catalyst.subsystems.vision.VisionSubsystem;
import frc.lib.catalyst.sysid.SysIdRoutine;
import frc.lib.catalyst.system.SystemCoreStatus;
import frc.lib.catalyst.util.AlertManager;
import frc.lib.catalyst.util.AllianceFlipUtil;
import frc.lib.catalyst.util.AutoStartCheck;
import frc.lib.catalyst.util.BatteryMonitor;
import frc.lib.catalyst.util.BrownoutMonitor;
import frc.lib.catalyst.util.RobotSummary;
import frc.lib.catalyst.util.DriverProfile;
import frc.lib.catalyst.util.HealthMonitor;
import frc.lib.catalyst.util.LoopMonitor;
import frc.lib.catalyst.util.RobotSafety;
import frc.lib.catalyst.util.RumbleEvents;
import frc.lib.catalyst.util.SystemCheck;
import frc.lib.catalyst.util.TunableNumber;
import frc.robot.NumbersTunables.Rumble;
import frc.robot.aiming.AimDriveShaper;
import frc.robot.aiming.AimedDrive;
import frc.robot.aiming.NumbersAiming;
import frc.robot.aiming.ManualShotReacquisition;
import frc.robot.aiming.ShotAim;
import frc.robot.autos.AutoRoutines;
import frc.robot.conveyor.Conveyor;
import frc.robot.deploy.Deploy;
import frc.robot.drive.AssistLevel;
import frc.robot.drive.DriveOwner;
import frc.robot.drive.DriverPreset;
import frc.robot.drive.FieldAbsoluteDrive;
import frc.robot.drive.FieldAssist;
import frc.robot.drive.FullOverdriveController;
import frc.robot.drive.Overdrive;
import frc.robot.drive.PivotTurn;
import frc.robot.feeder.Feeder;
import frc.robot.field.RebuiltFieldAnswers;
import frc.robot.hood.Hood;
import frc.robot.hub.HubActivity;
import frc.robot.intake.Intake;
import frc.robot.localization.HubTagMode;
import frc.robot.localization.LocalizationStatus;
import frc.robot.localization.ShotSteadiness;
import frc.robot.managers.HopperManager;
import frc.robot.managers.RobotManager;
import frc.robot.managers.RobotManagerState;
import frc.robot.power.PowerManager;
import frc.robot.power.SupplyLimits;
import frc.robot.shooter.Shooter;
import frc.robot.shooter.ShooterConfig;
import frc.robot.shooter.ShotCounter;
import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.MathUtil;
import org.wpilib.networktables.BooleanEntry;
import org.wpilib.networktables.DoubleEntry;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringEntry;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;

/**
 * Numbers: team 5805's offseason copy of team 581's 2026 comp bot, on Systemcore and FrcCatalyst
 * 2.x. The composition root - every device, mechanism and manager is built here, once, at robot
 * construction, and the op modes in {@link Robot} only say which of these to run.
 *
 * <p>Built here and not inside an op mode on purpose: a periodic registered from inside an op mode
 * is reaped when that op mode ends. Bindings are the opposite - {@link #bindControls} is called from
 * the Drive op mode's start, so Commands v3 scopes them to it and they go away with it.
 *
 * <p>Everything Catalyst 2.x offers that applies to Numbers is wired the way Catalyst X1 wires it:
 * the spec sheet and device roster (Console's Park view), the CAN plan in CANRegistry and its bus
 * health, the Pigeon and the Systemcore's own IMU as a pair, Physics Core with its limit on how hard
 * the robot may launch, three Limelights through VisionSubsystem, alerts, the auto chooser and its start
 * check, brownout prediction, driver feel and rumble, health checks, the loop monitor, the safety
 * watchdog, the pre-drive system check, Systemcore status, and the Console's tunables and controls
 * manifests.
 *
 * <p>Seams left for the follow-ups: aiming lands in {@link RobotManager}'s {@code TODO(aiming)}
 * stubs (the pose it needs is {@link #drive}'s, corrected by {@link #vision}); autonomous routines go
 * in {@link NumbersAutos} plus one annotated class in {@link Robot} each; an overdrive mode is one
 * more held binding in {@link #bindControls}.
 */
public final class Numbers {

  static {
    // WpilogSink() starts DataLogManager and mirrors to NetworkTables internally, so it must NOT be
    // wrapped in a CompoundSink alongside a NetworkTablesSink - that double-publishes every key.
    // In a static initialiser because every Catalyst class logs while it is being constructed.
    CatalystLog.setSink(new WpilogSink());
    // Tuning stays off until a mechanism is deliberately being tuned. Catalyst publishes tunables
    // under a hardcoded "Catalyst/Tuning" table and reads them live on a real robot - unlike 581,
    // whose tunables are simulation-only by construction.
    TunableNumber.disableTuning();
  }

  /**
   * Hopper CANrange "full" threshold. 581 reads the hopper capacity off a CANrange; the exact
   * distance is tuned on the real hopper. TODO(5805): tune on hardware; until then this reads "full"
   * under 90 mm.
   */
  private static final double HOPPER_FULL_DISTANCE_METERS = 0.090;

  /**
   * The CANrange reads 0.62 to 0.66 m to the floor of the empty hopper (on the robot, 2026-10-07) and
   * a Fuel is 0.15 m across, so anything nearer than this is Fuel. Not yet checked with Fuel in it.
   */
  private static final double FUEL_ABOARD_BELOW_METERS = 0.55;

  /** Live on {@code /Catalyst/Numbers/Hopper/FuelAboardBelowMeters}; saved on disable by NumbersTuning. */
  private final org.wpilib.networktables.NetworkTableEntry fuelAboardBelowMeters =
      org.wpilib.networktables.NetworkTableInstance.getDefault()
          .getEntry("/Catalyst/Numbers/Hopper/FuelAboardBelowMeters");

  // ------------------------------------------------------------------ hardware
  public final SwerveDrivetrain<TalonFX, TalonFX, CANcoder> drivetrain;
  public final SwerveSubsystem drive;
  public final Intake intake;
  public final Conveyor conveyor;
  public final Feeder feeder;
  public final Hood hood;
  public final Shooter shooter;
  public final Deploy deploy;
  /** The Pigeon, through Catalyst: the drivetrain's own Pigeon object is Phoenix's. */
  public final CatalystGyro pigeon;
  private boolean physicsAccelerationFresh;
  /** Systemcore's own IMU, paired with the Pigeon for angular acceleration and a cross-check. */
  public final SystemCoreIMU onboard;
  public final DualIMU imu;
  /** Null unless Constants.Power.PDH_PRESENT. */
  public final PowerDistribution pdh;
  public final VisionSubsystem vision;
  private final NumbersDriverView driverView = new NumbersDriverView();

  /** Shared read-only perception for auto/ARES consumers; no camera owns a drive or aim request. */
  public record CameraRigSnapshot(java.util.List<Constants.Vision.Camera> cameras,
      frc.lib.catalyst.subsystems.vision.VisionHealth.Summary health,
      Pose2d nativePose, Pose2d controlPose, double acceptedFixAgeSeconds,
      boolean motionUsable, boolean localizationTrusted) {}

  /** Uses the same fused native/shadow poses and localization gates as existing autonomous hooks. */
  public CameraRigSnapshot cameraRig() {
    return new CameraRigSnapshot(Constants.Vision.ALL, vision.health(), drive.getPose(),
        physics.motion().pose(), localization.secondsSinceFix(Timer.getTimestamp()),
        motionUsable(), localization.trustworthy() && motionUsable());
  }
  // The CANrange stays here so managers depend on validated BooleanSuppliers, not a device.
  // Numbers uses CANrange42 for bulk occupancy; it has no separate SmartIO tower sensor.
  private final CANrange hopperCanRange;

  // ------------------------------------------------------------------ brains
  public final HubActivity hubActivity;
  public final HopperManager hopperManager;
  public final RobotManager robotManager;
  /** 581's power manager on Catalyst's motors: each mechanism's supply limit, by what the robot is doing. */
  public final PowerManager power;
  /** 581's shot model on Catalyst X1's V8 heading control: where Numbers aims while it scores or feeds. */
  public final NumbersAiming aiming;
  /** Defend mode uses the existing brownout-protected drivetrain power allocation. */
  final Overdrive overdrive;
  private volatile boolean overdriveHeld;
  /**
   * Autonomy 2.1, shared control: the driver's command and the assists' proposals, blended under its
   * rules into the one velocity teleop sends (updateSharedControl, teleopDrive).
   */
  private final SharedControl shared = new SharedControl(new SharedControl.Config());
  private final double defaultHeadingRampSeconds = shared.config().rampSeconds;
  /** The acceleration limit on the blended velocity. */
  private final VelocityLimiter limiter = new VelocityLimiter();
  private final frc.robot.drive.ReversalAnchor reversalAnchor = new frc.robot.drive.ReversalAnchor();
  /** This loop's decision and the velocity to send; null outside teleop. */
  private volatile SharedControl.Decision sharedDecision;
  private volatile double[] sharedVelocity = {0.0, 0.0};
  /** When the decision was made: one too old to be this loop's is never sent. */
  private volatile double sharedDecisionTime = Double.NaN;
  /** What the sticks alone ask, for shadow mode and the log. */
  private volatile double[] rawVelocity = {0.0, 0.0};
  private volatile double rawOmega;
  private double lastSharedTime = Double.NaN;
  /** The field velocity the aim sent last loop, while it drives; null once teleop has taken it back. */
  private double[] aimSent;
  private boolean aimSentExternal;
  private volatile FieldAssist.Mode assistMode = FieldAssist.Mode.NONE;
  /** How much the shared control helps: the driver preset's level (DriverPreset), not a button. */
  private volatile AssistLevel assistLevel = DriverPreset.NEUTRAL.assistLevel;
  private DriverPreset preset = DriverPreset.NEUTRAL;
  private final StringEntry presetEntry = NetworkTableInstance.getDefault()
      .getStringTopic(NumbersTunables.PROFILE).getEntry(DriverPreset.NEUTRAL.name());
  private final DoubleEntry accelLimit = NetworkTableInstance.getDefault()
      .getDoubleTopic(NumbersTunables.ACCEL_LIMIT).getEntry(DriverPreset.NEUTRAL.accelMpsSq);
  private final DoubleEntry decelLimit = NetworkTableInstance.getDefault()
      .getDoubleTopic(NumbersTunables.DECEL_LIMIT).getEntry(DriverPreset.NEUTRAL.decelMpsSq);
  private final DoubleEntry holdKp = NetworkTableInstance.getDefault()
      .getDoubleTopic(NumbersTunables.HOLD_KP).getEntry(DriverPreset.NEUTRAL.holdKp);
  private final DoubleEntry faceTravelKp = NetworkTableInstance.getDefault()
      .getDoubleTopic(NumbersTunables.FACE_TRAVEL_KP).getEntry(Constants.Driving.FACE_TRAVEL_KP);
  private final DoubleEntry faceTravelMaxRate = NetworkTableInstance.getDefault()
      .getDoubleTopic(NumbersTunables.FACE_TRAVEL_MAX_RATE).getEntry(Constants.Driving.FACE_TRAVEL_MAX_RATE_RADPS);
  private final DoubleEntry unjamTap = NetworkTableInstance.getDefault()
      .getDoubleTopic(NumbersTunables.UNJAM_TAP).getEntry(Constants.Driving.UNJAM_TAP_S);
  private final DoubleEntry facePivotForward = NetworkTableInstance.getDefault()
      .getDoubleTopic(NumbersTunables.FACE_PIVOT_FORWARD).getEntry(Constants.Driving.FACE_PIVOT_FORWARD_M);
  /** The plain intake button, and the intake-and-face button: the intake runs while either is held. */
  private boolean intakeHeld;
  private boolean intakeOverdriveHeld;
  private volatile boolean faceTravelHeld;
  /** Where intake-and-face last pointed the robot, field radians; NaN until the stick has said. */
  private double faceTravelTarget = Double.NaN;
  /** Roughly how many balls have gone into the shooter this match. */
  private final ShotCounter shots = new ShotCounter();
  private final DoubleEntry turnDeadband = NetworkTableInstance.getDefault()
      .getDoubleTopic(NumbersTunables.TURN_DEADBAND).getEntry(Constants.Driving.TURN_DEADBAND);
  /** How far the pose can be trusted; answers RobotManager's two localization questions. */
  public final LocalizationStatus localization = new LocalizationStatus(new LocalizationStatus.Config());
  /** 581's hub-tag mode: while scoring, the cameras solve from our hub's tags only. */
  private final HubTagMode hubTags;
  /** 581's shot steadiness gate on the Pigeon's acceleration. */
  private final ShotSteadiness steadiness = new ShotSteadiness();
  private final DoubleEntry steadyThreshold = NetworkTableInstance.getDefault()
      .getDoubleTopic(NumbersTunables.STEADY_THRESHOLD).getEntry(ShotSteadiness.DEFAULT_THRESHOLD_MPS2);
  public final NumbersAutos autos;
  public final AutoStartCheck startCheck;
  public final PhysicsCore physics;
  public final PhysicsConstraints constraints;
  /** A little less launch margin for normal teleop; aimed driving retains the existing limits. */
  private final PhysicsConstraints responsiveTeleopConstraints;
  /** The pre-drive system check (the System check mode; Console's pre-match card). */
  public final SystemCheck checks;
  /** Wheel zeroing, module checks, and braking except during an explicit calibration hold. */
  final WheelSetup setup;
  /** The intake's and the hood's travel, measured by hand with the robot disabled. */
  final TravelSetup travelSetup;
  /** The Find motor mode. */
  final MotorFinder finder;
  public final SysIdRoutine driveSysId;
  private final SwerveRequest.SysIdSwerveTranslation sysIdRequest = new SwerveRequest.SysIdSwerveTranslation();
  /** Which id the Find motor mode runs; set it from the laptop before enabling. 581's front-left drive. */
  static final long FIND_MOTOR_ID_DEFAULT = 3;
  private final DoubleEntry findMotorId = NetworkTableInstance.getDefault()
      .getDoubleTopic(NumbersTunables.FIND_MOTOR_ID).getEntry(FIND_MOTOR_ID_DEFAULT);

  // ------------------------------------------------------------------ watchers
  public final LoopMonitor loop = new LoopMonitor();
  public final BrownoutMonitor brownout;
  /** The DualKey's held defend-mode surge, at most 15 s, then a slower recovery; see FullOverdrive. */
  private final FullOverdriveController fullOverdriveControl;
  /** What Catalyst Console reads that nothing else publishes - see ConsoleFeeds. */
  private final ConsoleFeeds feeds;
  /** A heading standard deviation no filter listens to: vision never moves the heading. */
  private static final double NO_VISION_HEADING = 1e9;

  // ------------------------------------------------------------------ people
  /**
   * 581 drives with two pads. Declared as the NI-DS Xbox type because it is the only gamepad class
   * the released WPILib 2027 alpha-6 ships; the named accessors assume an Xbox layout. A DualSense
   * reports a different one on the 2027 Driver Station (Catalyst X1 measured it), so check every
   * binding on the Driver Station's USB page before driving - docs/BRING_UP.md.
   */
  final CompatibleCommandGamepad driver = new CompatibleCommandGamepad(Constants.Controllers.DRIVER);

  /**
   * Driver feel, through Catalyst's DriverProfile: the translation sticks' deadband, response curve
   * and speed cap, live from /Catalyst/Numbers/Driver/. The linear response retains only the
   * configured small centre deadband. Rebuilt when a setting changes - a DriverProfile is immutable.
   */
  private volatile DriverProfile profile =
      buildProfile(Constants.Driving.DEFAULT_CURVE, Constants.Driving.DEADBAND, Constants.Driving.MAX_SPEED);
  private final StringEntry curveEntry = NetworkTableInstance.getDefault()
      .getStringTopic(NumbersTunables.CURVE).getEntry(Constants.Driving.DEFAULT_CURVE.name());
  private final DoubleEntry stickDeadband = NetworkTableInstance.getDefault()
      .getDoubleTopic(NumbersTunables.DEADBAND).getEntry(Constants.Driving.DEADBAND);
  private final DoubleEntry speedCap = NetworkTableInstance.getDefault()
      .getDoubleTopic(NumbersTunables.SPEED_CAP).getEntry(Constants.Driving.MAX_SPEED);
  private final BooleanEntry closedLoopVelocity = NetworkTableInstance.getDefault()
      .getBooleanTopic(NumbersTunables.CLOSED_LOOP_VELOCITY).getEntry(true);
  private final FieldAbsoluteDrive teleopFieldDrive = new FieldAbsoluteDrive(this::teleopVelocityMode);
  private final DoubleEntry rumbleStrength = NetworkTableInstance.getDefault()
      .getDoubleTopic(NumbersTunables.RUMBLE_STRENGTH).getEntry(1.0);
  private final DoubleEntry aimKp = NetworkTableInstance.getDefault()
      .getDoubleTopic(NumbersTunables.AIM_KP).getEntry(NumbersTunables.AIM_KP_DEFAULT);
  private final DoubleEntry aimMaxRate = NetworkTableInstance.getDefault()
      .getDoubleTopic(NumbersTunables.AIM_MAX_RATE).getEntry(NumbersTunables.AIM_MAX_RATE_DEFAULT);
  private final DoubleEntry aimExit = NetworkTableInstance.getDefault()
      .getDoubleTopic(NumbersTunables.AIM_EXIT_BEHIND).getEntry(ShotAim.EXIT_BEHIND_M);
  private final BooleanEntry aimTurns = NetworkTableInstance.getDefault()
      .getBooleanTopic(NumbersTunables.AIM_TURNS).getEntry(true);
  /** One switch per event Numbers buzzes for, all on by default - see buzz. */
  private final Map<Rumble, BooleanEntry> rumbleOn = rumbleSwitches();
  /** The pad's rumble, through Catalyst's RumbleEvents and the live strength. There is no second pad. */
  private final RumbleEvents rumble = new RumbleEvents(
      org.wpilib.driverstation.DriverStation.getGenericHID(Constants.Controllers.DRIVER), null,
      this::buzzStrength);

  // ------------------------------------------------------------------ state
  private boolean hasArmedHoming = false;
  private final NumbersTuning tuning;
  /** Set by a bring-up mode: the managers skip their loop and every mechanism is left neutral. */
  private volatile boolean managersPaused = false;

  private final HeadingContinuity headingContinuity = HeadingContinuity.forRobot();
  private final BooleanSupplier headingGyroReset;
  private boolean headingResetBaselineEstablished;
  private final org.wpilib.networktables.NetworkTableEntry headingRestartRequest =
      NetworkTableInstance.getDefault().getEntry(HeadingContinuity.NT + "RestartRequest");

  /** The field velocity an autonomous shooting leg is asking for, blue origin; null outside one. */
  private volatile double[] autoShotVelocity = null;

  /**
   * Whether anything has ever said where the robot is: a camera, or an auto's start mark. Until then
   * the pose is the origin it boots at, and a shot worked out from it is at a distance of 6 m on Blue
   * and 12 m on Red, from a robot that on Red is "outside its zone" and feeds instead of scoring.
   */
  private boolean posePlaced = false;
  private final ManualShotReacquisition manualShotSteering = new ManualShotReacquisition();
  // Only the real accepted vision sink writes these; odometry/Physics/heartbeat never do.
  private double acceptedShotFixCaptureSeconds = Double.NaN;
  // Accepted native camera poses are sufficient for auto acquisition even when the independent
  // inertial observer disagrees. Raw tag visibility/heartbeats and the authored start pose are not.
  private double acceptedNativeVisionCaptureSeconds = Double.NaN;
  private boolean acceptedShotFixAgrees;
  private final frc.robot.localization.FreshVisionShot freshVisionShot =
      new frc.robot.localization.FreshVisionShot();

  /** Defend mode is on: mechanisms stopped and deaf, the drive on overdrive. The driver's A. */
  private boolean defend = false;

  /** RB is down: overdrive, or intake priority while an intake button is too. */
  private boolean boostHeld = false;
  private String aimMotionSource = "UNAVAILABLE";
  private boolean forceShotNeedsRelease;

  /** Whether the intake rests pulled in when no intake button is down: until the first intake, and after D-pad up. */
  private boolean intakeRestsIn = true;
  private int guardedPlaceholderCount = -1;
  private DriveGuard.Verdict driveVerdict;
  private DriveGuard.Verdict calibrateVerdict;

  Numbers() {
    // WPILib 2027 Gamepad otherwise erases each stick axis below 0.1 before radial shaping.
    // Numbers owns the circular translation and independent turn deadbands; apply each only once.
    driver.getGamepad().setLeftXDeadband(0);
    driver.getGamepad().setLeftYDeadband(0);
    driver.getGamepad().setRightXDeadband(0);
    driver.getGamepad().setRightYDeadband(0);
    curveEntry.set(Constants.Driving.DEFAULT_CURVE.name());
    stickDeadband.set(Constants.Driving.DEADBAND);
    speedCap.set(Constants.Driving.MAX_SPEED);
    closedLoopVelocity.set(true);
    rumbleStrength.set(1.0);
    rumbleOn.values().forEach(on -> on.set(true));
    aimKp.set(NumbersTunables.AIM_KP_DEFAULT);
    aimMaxRate.set(NumbersTunables.AIM_MAX_RATE_DEFAULT);
    aimExit.set(ShotAim.EXIT_BEHIND_M);
    aimTurns.set(true);
    turnDeadband.set(Constants.Driving.TURN_DEADBAND);
    faceTravelKp.set(Constants.Driving.FACE_TRAVEL_KP);
    faceTravelMaxRate.set(Constants.Driving.FACE_TRAVEL_MAX_RATE_RADPS);
    unjamTap.set(Constants.Driving.UNJAM_TAP_S);
    facePivotForward.set(Constants.Driving.FACE_PIVOT_FORWARD_M);
    presetEntry.set(DriverPreset.NEUTRAL.name());
    accelLimit.set(DriverPreset.NEUTRAL.accelMpsSq);
    decelLimit.set(DriverPreset.NEUTRAL.decelMpsSq);
    holdKp.set(DriverPreset.NEUTRAL.holdKp);

    tuning = NumbersTuning.forRobot(); // Load shot/intake settings before constructing mechanisms.
    headingRestartRequest.setString(""); // Never replay an NT value retained from the old process.
    NetworkTableInstance.getDefault().getEntry(HeadingContinuity.NT + "RestartAck").setString("");
    NetworkTableInstance.getDefault().getEntry(HeadingContinuity.NT + "RestartProtocol").setInteger(1);

    // The spec sheet first, so everything built after it - the drivetrain, the cameras, every
    // Catalyst motor - adds itself to it (Console's Park view reads it).
    if (Constants.Power.PDH_PRESENT) {
      CANRegistry.register("PDH", Constants.Power.PDH_ID, "can_s" + Constants.Power.PDH_BUS_INDEX,
          "PowerDistributionHub");
    }
    pdh = Constants.Power.PDH_PRESENT
        ? new PowerDistribution(CANPort.valueOf("CAN_S" + Constants.Power.PDH_BUS_INDEX), Constants.Power.PDH_ID,
            PowerDistribution.ModuleType.REV)
        : null;
    publishIdentity();

    // The drivetrain claims its CAN ids before Phoenix builds a single device, so a clash with the
    // plan is an exception naming both rather than two devices answering one id.
    drivetrain = NumbersDrivetrain.createDrivetrain();
    drive = NumbersDrivetrain.createSubsystem(drivetrain);
    headingGyroReset = drivetrain.getPigeon2().getResetOccurredChecker();
    headingGyroReset.getAsBoolean(); // Establish this process's reset-event baseline.
    drivetrain.getPigeon2().getUpTime().setUpdateFrequency(10);
    // Theoretical wheel free speed at 12V, with a conservative 14.4V battery allowance. This is
    // an unseen-travel bound, independent of the driver's lower speed cap and current velocity.
    localization.config().maxPhysicalSpeedMps = drive.getMaxSpeedMPS() * 1.2;
    // Idle until an op mode says otherwise. A default drive command set here would take the sticks
    // during autonomous.
    drive.setDefaultCommand(drive.idle());
    setup = new WheelSetup(drivetrain);
    driveSysId = new SysIdRoutine(new SysIdRoutine.Config(), new SysIdRoutine.Mechanism(
        volts -> drivetrain.setControl(sysIdRequest.withVolts(volts.in(Volts))), null, drive));
    NumbersChecks.registerHealthChecks(drivetrain);

    // CatalystGyro claims the Pigeon's id itself; the drivetrain plan leaves it out for that reason.
    pigeon = new CatalystGyro(Constants.Drivetrain.PIGEON, Constants.DRIVETRAIN_BUS);
    onboard = new SystemCoreIMU(Constants.Chassis.SYSTEMCORE_MOUNT);
    imu = new DualIMU(pigeon, onboard, Constants.Chassis.PIGEON_POSITION, Constants.Chassis.SYSTEMCORE_POSITION);

    intake = new Intake();
    conveyor = new Conveyor();
    feeder = new Feeder();
    hood = new Hood(Constants.Mechanisms.HOOD_TRAVEL_DEG, !Constants.isPlaceholder(TravelSetup.HOOD_KEY));
    shooter = new Shooter();
    // Simulation has no rack to break and nobody to measure one: it runs 581's travel as measured.
    deploy = new Deploy(Constants.Mechanisms.DEPLOY_TRAVEL_MOTOR_ROTATIONS,
        RobotBase.isSimulation() || !Constants.isPlaceholder(TravelSetup.DEPLOY_KEY));
    travelSetup = new TravelSetup(deploy, hood);
    // Phoenix builds the deploy's two Talons, so Catalyst's roster never hears of them; Console's
    // header strip counts motors from it.
    var deployMotors = deploy.getMechanism().getDifferentialMechanism();
    DeviceRoster.registerMotor("DeployLeader", Constants.EXTENDER_BUS, Constants.Mechanisms.DEPLOY_LEADER,
        deployMotors.getLeader()::isConnected);
    DeviceRoster.registerMotor("DeployFollower", Constants.EXTENDER_BUS, Constants.Mechanisms.DEPLOY_FOLLOWER,
        deployMotors.getFollower()::isConnected);
    hopperCanRange = newHopperCanRange();
    hubActivity = new HubActivity();

    hopperManager =
        new HopperManager(
            deploy,
            intake,
            conveyor,
            feeder,
            () -> hopperRangeBelow(HOPPER_FULL_DISTANCE_METERS),
            // Numbers replaces 581's beam sensor with CANrange bulk occupancy. This reports Fuel
            // remaining in the hopper, never proof of an individual ball at the shooter.
            this::fuelAboard);
    // A sensor that is not answering reads 0 m; that is no Fuel, and the stow goes all the way in as
    // it always did.
    fuelAboardBelowMeters.setDefaultDouble(FUEL_ABOARD_BELOW_METERS);
    hopperManager.setFuelAboard(this::fuelAboard);
    // The scoring stroke also ends at seven inches; only actual idle-stow intent may release.
    deploy.setStowRecoveryAllowed(() -> hopperManager.getState()
        == frc.robot.managers.HopperManagerState.IDLE_STOWED && hopperManager.operatorWantsStow());
    // From the first loop, not from the Drive mode's start: an autonomous or a bring-up mode that
    // leaves the managers running would otherwise slide the intake out with no button down.
    hopperManager.setOperatorWantsStow(intakeRestsIn);
    robotManager = new RobotManager(hopperManager, hood, shooter, hubActivity);
    hopperManager.setCollectionPrespin(() -> robotManager.getState() == RobotManagerState.WARMUP_SCORE);
    robotManager.setChassisInclination(() -> freshChassisAngle(true), () -> freshChassisAngle(false));
    robotManager.setMeasuredChassisSpeedMps(() -> freshShuttleMotion().speedMps());
    robotManager.setMeasuredChassisTurnRateRadps(() -> freshShuttleMotion().turnRateRadps());

    // The battery and the shot, as 581 has them for this robot (frc.robot.power, frc.robot.aiming):
    // RobotManager asks the power manager for a state on each transition, and asks the aim its
    // questions (on target in the feeder-to-shooter time? moving too fast? which field zone?).
    power = new PowerManager(powerChannels());
    robotManager.setPowerManager(power);
    aiming = new NumbersAiming(
        new ShotAim(new AimDriveShaper(
            new AimDriveShaper.Config().maxModuleSpeed(drive.getMaxSpeedMPS()), wheelPositions())),
        new AimedDrive(this::teleopVelocityMode));
    aiming.shotAim().setTranslationCap(this::heldHubTranslationCap);
    aiming.setField(new RebuiltFieldAnswers(Numbers::red));
    aiming.setPosePlaced(() -> posePlaced);
    aiming.setTimeOfFlightTables(
        ShooterConfig.DISTANCE_TO_SCORE_TOF::get, ShooterConfig.DISTANCE_TO_FEED_TOF::get);
    robotManager.setAimingStatus(aiming);
    aiming.trackDriveOwnership();
    overdrive = new Overdrive(drive.getMaxSpeedMPS());

    RobotModel model = RobotModel.builder()
        .massKg(Constants.Chassis.MASS_KG)
        .footprintMeters(Constants.Chassis.TRACK_WIDTH_M, Constants.Chassis.WHEELBASE_M)
        .wheelRadiusMeters(TunerConstants.kWheelRadius.in(Meters))
        .centerOfMassHeightMeters(Constants.Chassis.CENTER_OF_MASS_HEIGHT_M)
        .coefficientOfFriction(Constants.Chassis.WHEEL_FRICTION)
        .momentOfInertiaKgM2(Constants.Chassis.MOI_KG_M2)
        .build();
    physics = PhysicsCore.builder()
        .robotModel(model)
        .kinematics(drivetrain.getKinematics())
        .poseSource(drive::getPose)
        .chassisSpeedsSource(drive::getChassisSpeeds)
        .moduleStatesSource(drive::getModuleVelocities)
        // Beta16 onboard acceleration reports HAL Error3 each loop. Use the fresh Pigeon
        // acceleration below; Physics Core derives yaw acceleration without the optional pair.
        .accelerationSource(this::freshPhysicsAcceleration)
        .withMotionObserver(true)
        .withVisionRecovery(true)
        .recoveryMaxSpeedMps(drive.getMaxSpeedMPS())
        .withGyroWheelOdometry(drivetrain.getModuleLocations()) // Diagnostic trial; control remains off pending qualification.
        .build();
    // Physics Core computes limits; applying them is this class's decision, in periodic(). The
    // chassis-only stability model ignores the deploy and the hood moving the centre of mass - a
    // follow-up can hand it an articulated model once those masses are known.
    constraints = PhysicsConstraints.builder()
        .physics(physics)
        .stability(StabilityModel.ofChassisOnly(model))
        .maxSpeedMps(drive.getMaxSpeedMPS())
        .build();
    responsiveTeleopConstraints = PhysicsConstraints.builder()
        .physics(physics)
        .stability(StabilityModel.ofChassisOnly(model))
        .maxSpeedMps(drive.getMaxSpeedMPS())
        .usableFraction(.95)
        .build();

    vision = new VisionSubsystem(visionConfig());
    // Hub-tag priority: whenever our hub's tags are in view, every camera solves from them alone, so
    // cameras on different tags cannot pull the pose apart. Without a hub tag all field tags return.
    hubTags = new HubTagMode(Constants.Vision.ALL.stream().map(Constants.Vision.Camera::name).toList());
    // RobotManager's localization questions (581's HealthManager and Localization) and the aim's
    // steadiness question (581's Imu), answered for real instead of by the port's permissive stubs.
    robotManager.setLocalization(this::shootingPoseHealthy, this::shootingPoseTrustworthy);
    robotManager.setNormalScoreSteeringGuards(manualShotSteering::turning, manualShotSteering::needsFix);
    aiming.setPoseUsable(this::shootingPoseHealthy);
    // The warm-up 581's robot does by itself - a full hopper in our zone spins the shooter up, and the
    // aim then turns the robot and caps its speed with no button held - only at assist level FULL.
    // Below that the shooter, the heading and the speed wait for the driver's shoot button.
    robotManager.setAutoWarmup(() -> assistLevel == AssistLevel.FULL);
    steadyThreshold.set(ShotSteadiness.DEFAULT_THRESHOLD_MPS2);
    aiming.setSteadiness(() -> steadiness.steady(NumbersTunables.knob(
        steadyThreshold.get(ShotSteadiness.DEFAULT_THRESHOLD_MPS2), 0.5, 20.0,
        ShotSteadiness.DEFAULT_THRESHOLD_MPS2)));

    // The driver explicitly selected conventional wheel/gyro navigation for auto paths. Capture
    // once for the pose and validity callbacks; normal shooting still uses its existing gates.
    var autoNavigation = new frc.robot.autos.AutoNavigationMotion(() -> {
      var frame = drivetrain.getStateCopy();
      return new frc.robot.autos.AutoNavigationMotion.Frame(frame.Pose, frame.Timestamp,
          drivetrain.isOdometryValid(), frame.Velocity.vx, frame.Velocity.vy, frame.Velocity.omega);
    }, com.ctre.phoenix6.Utils::getCurrentTimeSeconds);
    CatalystLog.log("Numbers/Auto/NavigationPoseSource", "PHOENIX_WHEEL_GYRO");
    autos = new NumbersAutos(drive,
        new AutoRoutines.AutoContext(drive, robotManager, power, Numbers::red, new AutoRoutines.AimedShot() {
              @Override
              public CatalystCommand shoot(double minSeconds, double maxSeconds) {
                return aimedShot(minSeconds, maxSeconds, null);
              }

              @Override
              public CatalystCommand shoot(double minSeconds, double maxSeconds,
                  java.util.function.Supplier<org.wpilib.math.geometry.Translation2d> target) {
                return aimedShot(minSeconds, maxSeconds, target);
              }

              @Override
              public CatalystCommand presetShot(double minSeconds, double maxSeconds) {
                return Numbers.this.presetShot(minSeconds, maxSeconds);
              }
            },
            // A camera fix accepted in the last three seconds: the wheels have had no time to wander.
            () -> localization.secondsSinceFix(Timer.getTimestamp()) < 3.0,
            () -> deploy.isFullyStowed(),
            new AutoRoutines.MovingAim() {
              @Override
              public boolean drive(double vxMps, double vyMps) {
                autoShotVelocity = new double[] {vxMps, vyMps};
                return aiming.drive(drivetrain);
              }

              @Override
              public double[] limitTranslation(double vxMps, double vyMps) {
                return aiming.shotAim().limitTranslation(vxMps, vyMps);
              }

              @Override
              public void end() {
                autoShotVelocity = null;
              }
            }, deploy::isBumpReady, autoNavigation::pose, autoNavigation::usable), () -> {
              double age = localization.secondsSinceFix(Timer.getTimestamp());
              return localization.healthy() && localization.trustworthy()
                  && Double.isFinite(age) && age >= 0 && age < .25;
            });
    startCheck = autos.startCheck(drive::getPose).tolerances(0.30, 10.0);
    checks = NumbersChecks.preDrive(this);
    HealthMonitor.systemCoreChecks();
    // Without a PDH the monitor still predicts from voltage alone; it just cannot see the load.
    brownout = BrownoutMonitor.builder()
        .totalCurrent(pdh != null ? pdh::getTotalCurrent : () -> 0.0)
        .build();
    fullOverdriveControl = new FullOverdriveController(
        FullOverdriveController.dualKeyPad(FullOverdriveController.PAD_PORT),
        // Defend mode without pulling the intake in: the driver keeps it wherever it was.
        FullOverdriveController.ignoredDashboardRequest(), () -> defend, on -> setDefend(on, false),
        RobotController::getBatteryVoltage, brownout::atRisk,
        () -> RobotState.isTeleop() && RobotState.isEnabled(), Timer::getTimestamp);
    // Two concurrent errors for half a second is a robot that should stop on its own: the drive
    // stops and the robot manager idles, which stops the shooter and the hopper.
    RobotSafety.configure(RobotSafety.Config.builder()
        .maxConcurrentErrors(2)
        .debounce(0.5)
        .onTrip(() -> {
          drive.driveRobotCentric(0, 0, 0);
          robotManager.idleRequest();
        })
        .build());
    // 581's field is rotationally symmetric, and so are their paths (docs/PORT_SPEC.md).
    AllianceFlipUtil.configure(Constants.FIELD_LENGTH_M, Constants.FIELD_WIDTH_M,
        AllianceFlipUtil.Symmetry.ROTATIONAL);

    finder = new MotorFinder(drivetrain, allTalons());
    findMotorId.set(FIND_MOTOR_ID_DEFAULT);

    // Which commit this is, compiled in by build.gradle's writeBuildInfo: tools/preflight.py and
    // tools/deploy.py compare it with the laptop's checkout, so nobody drives yesterday's code.
    CatalystLog.log("Numbers/Build/Commit", BuildInfo.COMMIT);
    CatalystLog.log("Numbers/Build/Dirty", BuildInfo.DIRTY);
    // After the autos: alpha-7 AutoSelector publishes its chooser directly at /Auto Selector.
    // ConsoleFeeds retains the other status feeds used by the desktop and tablet dashboards.
    feeds = new ConsoleFeeds(drive, drivetrain, "Auto Selector", autos.selector());
    CatalystLog.log("Tunables/.manifest", NumbersTunables.manifest());
    CatalystLog.log("Controls/.manifest", NumbersControls.manifest());

    // maple-sim has no WPILib 2027 build (its only release is compiled against edu.wpi.first), so
    // the drivetrain simulates on Phoenix's own model, stepped by Catalyst's SwerveSubsystem.
    // MapleSimSwerve.java is kept and excluded from compilation (build.gradle); restoring it is
    //   simSwerve = RobotBase.isSimulation() ? new MapleSimSwerve(drive, drivetrain) : null;
    // here, and simSwerve.update() in Robot.simulationPeriodic().

    refreshGuard();
    if (!driveVerdict.allowed()) {
      // Loud from the first second, not only when somebody tries to drive.
      DriverStationErrors.reportError("[Numbers] " + driveVerdict.message(), false);
    }
  }

  /** Every loop, enabled or not, from Robot.robotPeriodic(). */
  void periodic() {
    publishCameraHealth();
    tuning.periodic(!RobotState.isEnabled(), Timer.getTimestamp());
    intake.periodic(); // Keep both roller loads fresh and enforce jam recovery while managers are paused.
    shooter.updateTuning();
    CatalystLog.log("Numbers/Tuning/SavePending", tuning.pending());
    CatalystLog.log("Numbers/Tuning/SavedFile", tuning.hasSavedFile());
    CatalystLog.log("Numbers/Tuning/Error", tuning.error());
    CatalystLog.log("Numbers/Tuning/File", tuning.path());
    // record() is the loop period, and it is what publishes /Catalyst/Loop/Robot/ - begin() and end()
    // only time the work between them (Catalyst X1 brackets with those alone, and publishes nothing).
    loop.record();
    loop.begin();
    // With no op mode selected nothing runs the command scheduler - no Driver Station, or a pit
    // bench with none selected - so the mechanisms' and the drivetrain's periodics never tick and
    // the robot publishes nothing. Tick it here only then; the moment the Driver Station picks a
    // mode, that mode owns the scheduler, so nothing is ever ticked twice in a loop. The same goes
    // for Systemcore's own status, which the op mode publishes once a loop.

    updateHeadingContinuity();

    // The imperative main loop, 581-style: managers read sensors and set mechanism outputs every
    // tick, whether or not the robot is enabled (disabled, the outputs are neutral anyway).
    // First, what the rest of the loop reads: Physics Core on this loop's drivetrain state, and the
    // drivetrain's speed multiplier - the one place it is written. It is the driver's cap - 581's
    // normal 4.75 m/s, or the whole top speed in overdrive. A slower driver is the profile's speed
    // cap (Driver/SpeedCap, DriverPreset), set from the laptop, not a button.
    // Physics Core's scale is published beside it and never applied: on Catalyst X1 it stepped the
    // driver's top speed 181 times in a session ("shifting gears"), and a driver steers by eye. Pose
    // confidence decides what the robot may do by itself (LocalizationStatus), not how fast the
    // driver goes.
    // Phoenix updates asynchronously: module/chassis samples must come from the same native frame,
    // otherwise a turn between separate getState calls can manufacture per-wheel slip.
    var physicsFrame = drivetrain.getStateCopy(); // Snapshot; getState() shares a mutable native cache.
    double nativeAge = com.ctre.phoenix6.Utils.getCurrentTimeSeconds() - physicsFrame.Timestamp;
    double sampleTime = Timer.getTimestamp() - nativeAge;
    boolean nativeFresh = drivetrain.isOdometryValid() && Double.isFinite(nativeAge)
        && nativeAge >= 0 && nativeAge <= .035;
    if (nativeFresh && physicsFrame.Timestamp > lastNativeMotionTimestamp) {
      lastNativeMotionTimestamp = physicsFrame.Timestamp;
      Translation2d wheelFieldVelocity = new Translation2d(physicsFrame.Velocity.vx,physicsFrame.Velocity.vy)
          .rotateBy(physicsFrame.Pose.getRotation());
      // The shot gate's limits scale with the distance to the hub we score on (FreshVisionShot).
      var scoringHub = red() ? frc.robot.field.RebuiltField.RED_HUB_CENTER : frc.robot.field.RebuiltField.BLUE_HUB_CENTER;
      freshVisionShot.setHub(scoringHub.getX(), scoringHub.getY());
      freshVisionShot.recordMotion(sampleTime,wheelFieldVelocity.getX(),wheelFieldVelocity.getY());
      physics.update(new frc.lib.catalyst.physics.PhysicsSample(sampleTime, physicsFrame.Pose,
          physicsFrame.Velocity, physicsFrame.ModuleVelocities,
          RobotBase.isSimulation() ? simulatedPhysicsAcceleration(physicsFrame.Pose, physicsFrame.Velocity, sampleTime)
              : freshPhysicsAcceleration(physicsFrame.Timestamp),
          RobotBase.isSimulation() ? physicsFrame.Velocity.omega : drive.getYawRateRadPerSec()),
          physicsFrame.RawHeading, physicsFrame.ModulePositions);
    } else if (!nativeFresh) {
      physicsAccelerationFresh = false;
      freshVisionShot.recordMotion(Double.NaN,Double.NaN,Double.NaN);
      physics.invalidateMotion(Timer.getTimestamp(), "native odometry stale or invalid");
    } // The same raw native Timestamp is not a second motion measurement.
    observeIdealSimMotion();
    // The fallback scheduler consumes this loop's motion, not a stale certificate from the
    // previous loop. An active op mode remains the sole owner of its scheduler as before.
    if (DriverStationCompatibility.isNi() || RobotState.getOpModeId() == 0) {
      Scheduler.getDefault().run();
      SystemCoreStatus.getInstance().publish();
    }
    // Camera acquisition is a startup service, independent of enabling or mechanism homing.
    CatalystLog.log("Numbers/Vision/StartupSeeded", vision.isSeeded());
    CatalystLog.log("Numbers/Vision/AcquiringInitialPose",
        frc.robot.config.DSOptions.USE_TAG_LIMELIGHTS.get() && !vision.isSeeded());
    CatalystLog.log("Numbers/Localization/Recovery/Enabled", physics.visionRecoveryEnabled());
    CatalystLog.log("Numbers/Localization/Recovery/Count", physics.visionRecoveryCount());
    CatalystLog.log("Numbers/Localization/Recovery/Samples", (long) physics.visionRecoverySamples());
    CatalystLog.log("Numbers/Localization/Recovery/Why", physics.visionRecoveryReason());
    CatalystLog.log("Numbers/Localization/GyroWheel/ControlsMotion", physics.gyroWheelOdometryControlsMotion());
    physics.gyroWheelEstimate().ifPresent(wheels -> {
      CatalystLog.log("Numbers/Localization/GyroWheel/Valid", wheels.valid());
      CatalystLog.log("Numbers/Localization/GyroWheel/Inliers", (long) wheels.inliers());
      CatalystLog.log("Numbers/Localization/GyroWheel/RejectedModule", (long) wheels.rejectedModule());
      CatalystLog.log("Numbers/Localization/GyroWheel/ResidualMeters", wheels.residualMeters());
      CatalystLog.log("Numbers/Localization/GyroWheel/Why", wheels.reason());
    });
    CatalystLog.log("Numbers/Localization/NativeFrameAgeSeconds", nativeAge);
    brownout.update();
    // Before the overdrive below: full overdrive is defend mode, which the overdrive reads.
    fullOverdriveControl.periodic();
    // Overdrive: held, in teleop, not while shooting, and out on a brownout warning (see Overdrive).
    boolean overdriving = overdrive.update(overdriveHeld, RobotState.isTeleop() && RobotState.isEnabled(),
        aiming.shotAim().active(), brownout.atRisk());
    double scale = constraints.speedScale();
    double capScale = Math.min(1.0, overdrive.speedCapMps() / drive.getMaxSpeedMPS());
    double driverScale = driverSpeedScale();
    // After a full overdrive the driver is held to 80% for a while (FullOverdrive.speedScale).
    drive.setSpeedMultiplier(capScale * driverScale * fullOverdriveControl.speedScale());
    aiming.shotAim().setDriverSpeedScale(driverScale);
    syncIntakeBoost();

    if (!managersPaused) {
      hubActivity.periodic();
      deploy.periodic();
      updateLocalization();
      applyDriverPreset();
      updateSharedControl();
      countShots();
      // The aim first: RobotManager's shot gates ask it, and read their tables at its distances.
      updateAim();
      // RobotManager before the hopper, as its contract says: it issues the hopper's score, feed and
      // idle requests in its loop, and the hopper acts on them the same loop, not the next.
      robotManager.periodic();
      hopperManager.periodic();
    }
    CatalystLog.log("Numbers/ManagersPaused", managersPaused);
    var viewMotion = physics.motion();
    driverView.update(new NumbersDriverView.Input(Timer.getTimestamp(), viewMotion.timestampSeconds(),
        viewMotion.pose().getX(), viewMotion.pose().getY(), viewMotion.pose().getRotation().getRadians(),
        localization.healthy() && motionUsable() && !managersPaused,
        org.wpilib.driverstation.MatchState.getAlliance()
            .map(a -> a == org.wpilib.driverstation.Alliance.RED ? "red" : "blue").orElse("unknown"),
        RobotState.isEnabled(), RobotState.isTeleop(), lastSharedTime,
        rawVelocity[0], rawVelocity[1], rawOmega))
        .ifPresent(s -> CatalystLog.log(NumbersDriverView.LOG_KEY, s.json()));
    CatalystLog.log("Numbers/Shot/ChassisInclinationDeg", robotManager.chassisInclinationDeg());
    CatalystLog.log("Numbers/Shot/ChassisLevel", robotManager.chassisLevelForShot());
    CatalystLog.log("Numbers/Shot/ChassisInclinationLimitDeg", RobotManager.MAX_NORMAL_SHOT_INCLINATION_DEG);
    CatalystLog.log("Numbers/IntakeRestsIn", intakeRestsIn);
    CatalystLog.log("Numbers/DefendMode", defend);
    CatalystLog.log("Numbers/Hopper/CanRangeConnected", hopperCanRange.isConnected());
    CatalystLog.log("Numbers/Hopper/CanRangeMeters", hopperCanRange.getDistance().getValueAsDouble());
    CatalystLog.log("Numbers/Hopper/FullBelowMeters", HOPPER_FULL_DISTANCE_METERS);

    power.setTurbo(overdriving);
    // Scoring/shuttling keeps its feeder and shooter allocation even if RB is also held.
    syncIntakeBoost();
    power.periodic();
    CatalystLog.log("Numbers/DriveOwner", DriveOwner.of(
        RobotState.isAutonomous() && RobotState.isEnabled(), aiming.shotAim().active()).name());
    publishPad();
    // Console's speed readout: overdrive's stripes and the TOP badge.
    CatalystLog.log("Drive/Overdrive", overdriving);
    CatalystLog.log("Drive/SpeedCapMps", drive.getMaxSpeedMPS() * drive.getSpeedMultiplier());
    applyDriverFeel();
    // Stepped after the scheduler has run, as RumbleEvents asks.
    rumble.update();
    // CatalystOpMode ticks this too while a mode is selected; the monitor rate-limits itself.
    HealthMonitor.getInstance().update();
    if (!RobotState.isEnabled()) {
      startCheck.update();
    }
    setup.glideAfterAuto(AutoRoutines.glideRequested() && !RobotState.isTeleop());
    setup.periodic();
    travelSetup.periodic();
    feeds.update();
    refreshGuard();
    CatalystLog.log("Numbers/Speed", drive.getCurrentSpeed());
    CatalystLog.log("Numbers/SpeedScale", scale);
    CatalystLog.log("Numbers/PhysicsAdvice", constraints.explain());
    CatalystLog.log("Numbers/PhysicsCaution", constraints.isCautionAdvised());
    CatalystLog.log("Numbers/Driver/ActiveCurve", profile.curve().name());
    // /Catalyst/Status/BatteryVolts, which is the key Catalyst Console and Catalyst Tab both try
    // FIRST. This used to publish the same number to Numbers/BatteryVolts, a robot-specific key that
    // neither dashboard reads - so the voltage was in the log and the pit still showed a blank
    // battery. BatteryMonitor exists because that was true of every 2.x robot, not just this one.
    //
    // Still from the controller rather than the PDH: the same number, and a PDH that is not on the
    // bus reports a CAN error on every call.
    BatteryMonitor.update();
    // The headline rollup (/Catalyst/Tablet/Summary) and the match clock (/Catalyst/Match/TimeLeft).
    // Both dashboards were reconstructing "is this robot all right" from about fifteen subscriptions
    // with slightly different thresholds, which is how two screens in one pit disagree; and both read
    // a match clock that nothing published. Every number in the rollup was already being computed.
    RobotSummary.update();
    // Kept beside them: tools/record.py and tools/run-report.py read this key.
    CatalystLog.log("Numbers/BatteryVolts", RobotController.getBatteryVoltage());
    loop.end();
  }

  // ---------------------------------------------------------------- match phases

  /** The Drive op mode has started: 581's teleop hooks, then the sticks - or a refusal. */
  void startTeleop() {
    // An auto's glide ends here: teleop always drives braked.
    AutoRoutines.endGlide();
    setup.glideAfterAuto(false);
    armHomingOnFirstEnable();
    hubActivity.teleopInit();
    robotManager.teleopInit();
    // An auto the clock cut off between its START_INTAKE and its STOP_INTAKE leaves the request
    // standing: teleop began intaking with no button down, and D-pad up could not pull it in.
    hopperManager.setDriverWantsIntake(false);
    hopperManager.setDriverWantsEject(false);
    DriveGuard.Verdict v = guard(DriveGuard.Use.DRIVE);
    if (v.allowed()) {
      drive.setDefaultCommand(teleopDrive());
    } else {
      // Not x-braked: with an unconfirmed CAN plan a "steer" id may be a drive motor, and an
      // unzeroed wheel steers to the wrong angle. Uncommanded is still; the neutral mode brakes.
      drive.setDefaultCommand(drive.idle());
      refuse("Drive", v);
    }
    bindControls(v.allowed());
  }

  /** The Drive op mode has ended: nobody holds the sticks any more. */
  void endTeleop() {
    manualShotSteering.reset();
    drive.setDefaultCommand(drive.idle());
    // The bindings go with the mode; a button still held as it ended must not stay pressed.
    overdriveHeld = false;
    boostHeld = false;
    defend = false;
    power.setPrioritizeIntake(false);
    intake.setDriverBoost(false);
    robotManager.setDefending(false);
    intakeHeld = false;
    intakeOverdriveHeld = false;
    faceTravelHeld = false;
    faceTravelTarget = Double.NaN;
    hopperManager.setDriverWantsIntake(false);
    hopperManager.setDriverWantsEject(false);
    robotManager.holdShoot(false);
    robotManager.holdScore(false);
    robotManager.holdShuttle(false);
    robotManager.holdForceShoot(false);
    robotManager.holdManualShuttle(false);
    robotManager.endUnjam();
  }

  /**
   * An autonomous op mode has started: 581's auto hooks, then the routine - unless it drives and the
   * drivetrain may not, when it is a refusal that says why and moves nothing.
   *
   * @param drives false only for a routine that never commands the drivetrain, which the guard
   *     then has no reason to refuse
   */
  Command autonomous(String name, boolean drives, Supplier<? extends Command> routine) {
    acceptedNativeVisionCaptureSeconds = Double.NaN;
    armHomingOnFirstEnable();
    hubActivity.autonomousInit();
    shots.reset();
    seedAutoStart(name);
    return drives ? guarded(name, DriveGuard.Use.DRIVE, routine) : routine.get();
  }

  /**
   * Where an auto starts from. With the pose at least HEALTHY, vision's pose stands - it catches a
   * robot set down 20 cm off its mark. Otherwise, for a routine that names a start (581's four), the
   * pose is reset to it: the routines drive to field coordinates, and a pose vision never placed is
   * wherever the robot last was, or the origin. ResetPoseForAuto off leaves the pose alone.
   *
   * <p>A routine that starts in a trench always starts from its mark, so Left and Right begin alike.
   * For any other routine a camera that can see a tag as it starts wins: the robot then knows where it
   * is, wherever it was set down, and the path is joined from there.
   */
  private void seedAutoStart(String name) {
    String from = "VISION";
    // A camera fix accepted within the last second is a camera looking at a tag right now.
    boolean seeingATag = shootingHeadingReferenced() && localization.healthy()
        && localization.secondsSinceFix(Timer.getTimestamp()) < 1.0;
    var start = autos.startPoseFor(name);
    // The heading is the gyro's and never a tag's, and the camera's position is worked out from it.
    // A robot switched on where it was set down, sideways in a trench, has a heading a quarter turn
    // out, and a camera fix made with it is somewhere else on the field. So a fix only stands if the
    // heading is near the one the routine starts at; otherwise the mark is the better pose.
    boolean headingAgrees = start.isEmpty()
        || Math.abs(start.get().getRotation().minus(drive.getPose().getRotation()).getDegrees())
            <= 20.0;
    // A trench sweep starts from its mark on both sides. Only the outpost-side trench has a tag in
    // view there: CAMIS Q12 (Right) took a fix 24 cm and 3.5 degrees off the mark and drove a different
    // route, while every Left match, blind, reset to the mark. Fixes on the way out correct either side.
    if (autos.startsInTrench(name) && start.isPresent() && frc.robot.config.DSOptions.RESET_POSE_FOR_AUTO.get()) {
      Pose2d camera = drive.getPose();
      drive.resetPose(start.get());
      recordHeadingReference("AUTO START");
      physics.seedMotionAtRest(start.get());
      posePlaced = true;
      CatalystLog.log("Numbers/Auto/StartCameraOffsetM", seeingATag
          ? camera.getTranslation().getDistance(start.get().getTranslation()) : Double.NaN);
      CatalystLog.log("Numbers/Auto/PoseFrom", seeingATag ? "START POSE (trench mark; camera logged)" : "START POSE");
      return;
    }
    if (seeingATag && headingAgrees) {
      from = "VISION";
    } else if (seeingATag || !shootingHeadingReferenced() || !localization.healthy() || autos.startsBlind(name)) {
      if (start.isPresent() && frc.robot.config.DSOptions.RESET_POSE_FOR_AUTO.get()) {
        drive.resetPose(start.get());
        recordHeadingReference("AUTO START");
        physics.seedMotionAtRest(start.get());
        posePlaced = true;
        from = seeingATag ? "START POSE (the heading was not the routine's)" : "START POSE";
      } else {
        from = start.isPresent() ? "NOTHING (ResetPoseForAuto off)" : "NOTHING (routine needs none)";
      }
    }
    CatalystLog.log("Numbers/Auto/PoseFrom", from);
  }

  /** Arms the hood and deploy homing sequences the first time the robot is enabled for a match. */
  private void armHomingOnFirstEnable() {
    if (!hasArmedHoming) {
      hasArmedHoming = true;
      armHoming();
    }
  }

  /**
   * Has the hood and the deploy take their zero. Neither has an absolute encoder, and both refuse to
   * move without a zero. Neither drives into a stop to find one: the robot is switched on with the
   * hood down and the intake stowed, and that is where they are (Hood.home, Deploy.home).
   */
  public void armHoming() {
    robotManager.homeShooterHoodRequest();
    hopperManager.homeDeployRequest();
  }

  // ---------------------------------------------------------------- driving

  /**
   * Teleop, as one command for the whole mode: it sends what updateSharedControl decided this loop.
   * One command, so nothing interrupts it and nothing has to come back - the aim and the assists
   * change what is decided, never who holds the drivetrain.
   *
   * <p>Everything it sends is on the field (Blue Alliance origin), through driveFieldAbsolute: the
   * sticks are turned into that frame before the blend, and a field velocity sent through the
   * operator-perspective request is what ran the robot away on Red.
   */
  CatalystCommand teleopDrive() {
    return drive.run(() -> {
          SharedControl.Decision d = sharedDecision;
          // No decision, or one the loop has stopped renewing (the managers paused, a loop overrun):
          // stand still rather than keep sending what the sticks said a while ago.
          if (d == null || !FieldAbsoluteDrive.freshDecision(Timer.getTimestamp(), sharedDecisionTime,
              Constants.Driving.STALE_DECISION_S)) {
            teleopFieldDrive.apply(drivetrain, 0.0, 0.0, 0.0);
            return;
          }
          // The aim owns the heading with its own controller and feedforward (aiming.drive). A loop
          // it has nothing usable for, the driver's velocity goes out with no turn.
          if (d.external() && aiming.drive(drivetrain)) {
            aimSent = aiming.shotAim().velocity();
            aimSentExternal = true;
            return;
          }
          if (aimSent != null && (aimSentExternal || !aiming.shotAim().active())) {
            // The aim has just let go. While it drove it held the speed under its own cap, and the
            // limiter kept following the stick; sending the limiter's velocity now would step the
            // robot from the aim's speed to the stick's in one loop. It picks up from what the aim
            // was sending instead, and climbs from there at the launch limit.
            limiter.reset(aimSent[0], aimSent[1]);
            sharedVelocity = limiter.velocity();
            aimSent = null;
            aimSentExternal = false;
          }
          if (frc.robot.config.DSOptions.ASSIST_SHADOW.get()) {
            // Shadow mode: the decision is computed and logged; the sticks alone drive.
            double[] raw = rawVelocity;
            double[] limited = frc.robot.drive.DriverVelocity.cap(raw[0], raw[1], heldHubTranslationCap());
            teleopFieldDrive.apply(drivetrain, limited[0], limited[1], rawOmega);
            return;
          }
          double[] v = aiming.shotAim().limitTranslation(sharedVelocity[0], sharedVelocity[1]);
          double rotationCap = drive.getMaxAngularRate() * driverSpeedScale();
          teleopFieldDrive.apply(drivetrain, v[0], v[1],
              Math.clamp(d.omega(), -rotationCap, rotationCap));
          if (aiming.shotAim().active()) {
            // A driver's turn override keeps the shot's cap. Remember the actual sent velocity so
            // releasing the shot resumes the acceleration limiter here, not at its uncapped request.
            aimSent = v;
          }
        })
        .beforeStarting(this::resetSharedControl)
        .withName("Teleop drive");
  }

  /** Autonomous always retains its established native open-loop requests. */
  private boolean teleopVelocityMode() {
    return RobotState.isTeleop() && closedLoopVelocity.get(true);
  }

  /** Holding hub shoot caps translation during pre-spin, manual yaw and pose/readiness loss. */
  private double heldHubTranslationCap() {
    return RobotState.isEnabled() && RobotState.isTeleop() && !defend && robotManager.hubRequestHeld()
        ? ShotAim.SCORE_SPEED_CAP_MPS * driverSpeedScale() : Double.POSITIVE_INFINITY;
  }

  /** Read-only command evidence; this is what was issued, not a measured physical speed. */
  frc.robot.drive.FieldAbsoluteDrive.RequestSnapshot lastTeleopRequest() {
    return teleopFieldDrive.lastRequest();
  }

  /**
   * The turn stick uses its independent live deadband so centre drift can be adjusted separately
   * from translation. Both defaults retain only a small centre-noise allowance.
   */
  private double turnStick(CommandGamepad pad) {
    double deadband = NumbersTunables.knob(turnDeadband.get(Constants.Driving.TURN_DEADBAND), 0.0, 0.4,
        Constants.Driving.TURN_DEADBAND);
    return MathUtil.applyDeadband(-pad.getRightX(), deadband);
  }

  /** The shared control forgets what it held: when teleop's command starts, and when the heading is reset. */
  void resetSharedControl() {
    shared.config().rampSeconds = defaultHeadingRampSeconds;
    shared.reset();
    reversalAnchor.reset();
    var speeds = drive.getChassisSpeeds();
    double heading = drive.getPose().getRotation().getRadians();
    // The limiter starts from the robot's own field velocity, so taking over a moving robot is not a step.
    limiter.reset(speeds.vx * Math.cos(heading) - speeds.vy * Math.sin(heading),
        speeds.vx * Math.sin(heading) + speeds.vy * Math.cos(heading));
    lastSharedTime = Double.NaN;
    aimSent = null;
    aimSentExternal = false;
  }

  /**
   * The driver's preset, when the one chosen on Driver/Profile changes: its numbers go into the live
   * knobs, so a session with that driver can tune them from there.
   */
  private void applyDriverPreset() {
    DriverPreset chosen = DriverPreset.parse(presetEntry.get(), preset);
    if (chosen != preset) {
      preset = chosen;
      speedCap.set(chosen.speedCap);
      accelLimit.set(chosen.accelMpsSq);
      decelLimit.set(chosen.decelMpsSq);
      holdKp.set(chosen.holdKp);
      assistLevel = chosen.assistLevel;
    }
    CatalystLog.log("Numbers/Shared/Profile", preset.name());
    CatalystLog.log("Numbers/Driver/TranslationShaping", preset == DriverPreset.VETERAN ? "RADIAL" : "PER_AXIS");
    CatalystLog.log("Numbers/Shared/AssistLevel", assistLevel.name());
    // Published enabled or not: the drive team must see shadow mode before the match starts.
    CatalystLog.log("Numbers/Shared/Shadow", frc.robot.config.DSOptions.ASSIST_SHADOW.get());
  }

  /**
   * One assist level up or down. On no button: the level is the driver preset's (DriverPreset), set
   * in code. The simulation tests step it to drive each level.
   */
  void stepAssistLevel(boolean up) {
    assistLevel = up ? assistLevel.up() : assistLevel.down();
  }

  AssistLevel assistLevel() {
    return assistLevel;
  }

  /**
   * Shared control, once a loop in teleop: the sticks, the assists' proposals, and SharedControl's
   * decision under its rules - the driver's turn stick wins the same loop, an assist never speeds the
   * robot up or sends it against the driver, a new heading owner ramps in, and one owns the heading at
   * a time. Then the acceleration limit. teleopDrive sends the result; the aim reads the same velocity.
   *
   * <p>The heading's owners, in order: the driver's turn stick, the aim while RobotManager shoots, the
   * bump snap, intake and face, the hold.
   */
  private void updateSharedControl() {
    if (!RobotState.isTeleop() || !RobotState.isEnabled()) {
      manualShotSteering.reset();
      reversalAnchor.reset();
      sharedDecision = null;
      sharedVelocity = new double[] {0.0, 0.0};
      rawVelocity = new double[] {0.0, 0.0};
      rawOmega = 0.0;
      assistMode = FieldAssist.Mode.NONE;
      lastSharedTime = Double.NaN;
      CatalystLog.log("Numbers/Assist", FieldAssist.Mode.NONE.name());
      CatalystLog.log("Numbers/Shared/HeadingOwner", SharedControl.NONE);
      return;
    }
    double now = Timer.getTimestamp();
    double dt = Double.isNaN(lastSharedTime) ? 0.02 : Math.clamp(now - lastSharedTime, 0.0, 0.1);
    lastSharedTime = now;

    // The sticks, on the field.
    CommandGamepad pad = driver;
    double speed = drive.getMaxSpeedMPS() * drive.getSpeedMultiplier();
    DriverProfile drivingProfile = defend
        ? buildProfile(profile.curve(), profile.deadband(), 1.0) : profile;
    double[] shaped = frc.robot.drive.DriverVelocity.shapeTranslation(
        drivingProfile, preset, -pad.getLeftY(), -pad.getLeftX());
    double[] asked = AimedDrive.toField(shaped[0] * speed, shaped[1] * speed, red());
    // Every preset preserves the input angle; the cap applies to the vector magnitude.
    double cap = speed * drivingProfile.maxSpeed();
    double askedSpeed = Math.hypot(asked[0], asked[1]);
    if (askedSpeed > cap && askedSpeed > 0.0) {
      asked[0] *= cap / askedSpeed;
      asked[1] *= cap / askedSpeed;
    }
    double turn = turnStick(pad);
    boolean freshNativeFix = freshVisionAimUsable();
    manualShotSteering.update(now, true, robotManager.normalScoreHeld(), turn != 0.0,
        freshNativeFix ? freshVisionShot.captureSeconds() : acceptedShotFixCaptureSeconds,
        freshNativeFix || acceptedShotFixAgrees && localization.healthy() && localization.trustworthy());
    CatalystLog.log("Numbers/Shot/ManualTurn", manualShotSteering.turning());
    CatalystLog.log("Numbers/Shot/NeedsPostTurnTagFix", manualShotSteering.needsFix());
    double omega = turn * drive.getMaxAngularRate() * drive.getSpeedMultiplier();
    rawVelocity = asked;
    rawOmega = omega;

    Pose2d pose = drive.getPose();
    double heading = pose.getRotation().getRadians();
    AssistLevel level = defend ? AssistLevel.OFF : assistLevel;
    boolean aimActive = aiming.shotAim().active() && aimTurns.get(true);

    // The field assists: FULL only, with the pose at least HEALTHY, and never across the aim.
    FieldAssist.Mode mode = FieldAssist.Mode.NONE;
    if (level.usesField() && localization.healthy() && !aimActive) {
      mode = FieldAssist.choose(pose.getX(), pose.getY(), asked[0], asked[1],
          frc.robot.config.DSOptions.USE_TRENCH_ASSIST.get(), frc.robot.config.DSOptions.USE_BUMP_ASSIST.get(),
          assistMode);
    }
    assistMode = mode;

    List<SharedControl.HeadingProposal> headings = new ArrayList<>(3);
    if (aimActive) {
      headings.add(SharedControl.HeadingProposal.external("AIM", "the shot"));
    }
    if (mode == FieldAssist.Mode.BUMP) {
      headings.add(SharedControl.HeadingProposal.to("BUMP", FieldAssist.bumpHeading(heading), aimKpValue(),
          aimMaxRateValue() * driverSpeedScale(), "squaring to the bump"));
    }
    double faceYawRate = faceTravelHeld ? freshFaceYawRate() : Double.NaN;
    if (faceTravelHeld) {
      // Intake and face, held: the intake end (the robot's front) turns to wherever the left stick
      // points, the way a character in a third-person game faces the way it runs. It is the driver's
      // own button, so it works at every assist level; the turn stick still takes the heading the
      // moment it moves, and the aim and the bump snap come first. With the stick let go the robot
      // finishes turning to where it last pointed, and stays.
      if (askedSpeed >= Constants.Driving.FACE_TRAVEL_MIN_STICK * cap && cap > 0.0) {
        faceTravelTarget = Math.atan2(asked[1], asked[0]);
      }
      if (Double.isFinite(faceTravelTarget)) {
        headings.add(frc.robot.drive.IntakeFacing.proposal(faceTravelTarget, heading,
            NumbersTunables.knob(faceTravelKp.get(Constants.Driving.FACE_TRAVEL_KP), 0.0, 15.0,
                Constants.Driving.FACE_TRAVEL_KP),
            NumbersTunables.knob(faceTravelMaxRate.get(Constants.Driving.FACE_TRAVEL_MAX_RATE_RADPS), 0.5, 10.0,
                Constants.Driving.FACE_TRAVEL_MAX_RATE_RADPS) * driverSpeedScale(), faceYawRate, mode == FieldAssist.Mode.BUMP));
      }
    }
    if (level.smooths() && Math.hypot(asked[0], asked[1]) > 0.0) {
      // Only while translating: a parked robot has no heading to keep, and one on blocks cannot turn.
      headings.add(SharedControl.HeadingProposal.hold("HOLD",
          NumbersTunables.knob(holdKp.get(preset.holdKp), 0.0, 15.0, preset.holdKp),
          Constants.Driving.HOLD_MAX_RATE_RADPS * driverSpeedScale(), "holding the heading"));
    }
    Optional<SharedControl.TranslationProposal> translation = Optional.empty();
    if (mode == FieldAssist.Mode.TRENCH) {
      double[] bent = FieldAssist.trenchVelocity(pose.getX(), pose.getY(), asked[0], asked[1]);
      translation = Optional.of(new SharedControl.TranslationProposal("TRENCH", bent[0], bent[1],
          "centring on the trench"));
    }

    shared.config().rampSeconds = frc.robot.drive.IntakeFacing.rampSeconds(
        faceTravelHeld, faceTravelTarget, turn != 0.0, aimActive,
        mode == FieldAssist.Mode.BUMP, defaultHeadingRampSeconds);
    SharedControl.Decision d = shared.decide(now,
        new SharedControl.Driver(asked[0], asked[1], omega, turn != 0.0), heading,
        Math.toRadians(pigeon.getYawRate()), headings, translation);

    // Intake and face turns the robot about the intake, not about its centre: the intake goes where
    // the stick says and the back swings round behind it, where a turn about the centre would swing
    // the intake sideways off the line the driver is steering it along. Only while the facing owns the
    // heading - the driver's own turn stick, the aim and the bump snap turn about the centre as they
    // always have. Before the acceleration limit, so the swing is held to what the carpet allows: at
    // the full turn rate the centre goes round the intake at about a g, and the limit rounds that off.
    double wantX = d.vx();
    double wantY = d.vy();
    double pivot = 0.0;
    if (d.headingOwner().equals("FACE")) {
      pivot = NumbersTunables.knob(facePivotForward.get(Constants.Driving.FACE_PIVOT_FORWARD_M), 0.0, 0.9,
          Constants.Driving.FACE_PIVOT_FORWARD_M);
      double[] centre = PivotTurn.centreVelocity(wantX, wantY, d.omega(), heading, pivot);
      wantX = centre[0];
      wantY = centre[1];
    }

    // The acceleration limits: the preset's, lowered to what Physics Core says the carpet and the
    // robot's stability allow - but never under a floor, so a bad model cannot make the robot crawl
    // or refuse to stop. Asked along the way the velocity is about to change: a robot is steadier
    // one way than another. The launch keeps Physics Core's margin; braking gets the whole of what
    // the model allows, because past that the wheels only skid - the robot stops no sooner and the
    // odometry loses the distance.
    // The aim may allocate less translation than the shared control asked. Follow its actual last
    // command, rather than accumulating a hidden full-speed command behind the scoring cap.
    if (aimActive && aimSent != null) limiter.reset(aimSent[0], aimSent[1]);
    // A target can run ahead of the actual wheels. On a new un-aimed reversal, brake from fresh
    // measured motion rather than first spending time braking that unattained target. Phoenix's
    // capture timestamp uses its own monotonic epoch, not WPILib Timer's epoch.
    var measuredState = drivetrain.getState();
    double nativeAge = com.ctre.phoenix6.Utils.getCurrentTimeSeconds() - measuredState.Timestamp;
    double measuredHeading = measuredState.Pose.getRotation().getRadians();
    double measuredX = measuredState.Velocity.vx * Math.cos(measuredHeading)
        - measuredState.Velocity.vy * Math.sin(measuredHeading);
    double measuredY = measuredState.Velocity.vx * Math.sin(measuredHeading)
        + measuredState.Velocity.vy * Math.cos(measuredHeading);
    double retainedSpeed = Math.hypot(limiter.velocity()[0], limiter.velocity()[1]);
    boolean reanchored = reversalAnchor.update(limiter,
        RobotState.isTeleopEnabled() && !aiming.shotAim().active() && level.smooths(),
        wantX, wantY, measuredX, measuredY, nativeAge,
        drivetrain.isOdometryValid() && motionUsable() && !physics.analyze().isDisturbed(), drive.getMaxSpeedMPS(),
        measuredState.Timestamp);
    double[] sending = limiter.velocity();
    double changeX = wantX - sending[0];
    double changeY = wantY - sending[1];
    PhysicsConstraints launchConstraints = !aiming.shotAim().active() && RobotState.isTeleopEnabled()
        ? responsiveTeleopConstraints : constraints;
    double launchLimit = Math.hypot(changeX, changeY) > 1e-6
        ? launchConstraints.maxAccelerationMpsSq(new Translation2d(changeX, changeY))
        : launchConstraints.maxAccelerationMpsSq();
    double brakingLimit = physics.drivetrainModel().maxSafeAccelerationMpsSq();
    double accel = Double.POSITIVE_INFINITY;
    double decel = Double.POSITIVE_INFINITY;
    if (level.smooths()) {
      accel = NumbersTunables.knob(accelLimit.get(preset.accelMpsSq), 1.0, 30.0, preset.accelMpsSq);
      decel = NumbersTunables.knob(decelLimit.get(preset.decelMpsSq), 1.0, 30.0, preset.decelMpsSq);
      if (Double.isFinite(launchLimit) && launchLimit > 0.0) {
        accel = Math.min(accel, Math.max(launchLimit, Constants.Driving.MIN_ACCEL_LIMIT_MPS2));
      }
      if (Double.isFinite(brakingLimit) && brakingLimit > 0.0) {
        decel = Math.min(decel, Math.max(brakingLimit, Constants.Driving.MIN_DECEL_LIMIT_MPS2));
      }
    }
    sharedVelocity = frc.robot.drive.DriverVelocity.limit(limiter, dt, wantX, wantY, accel, decel,
        Math.min(aiming.shotAim().capMps(), cap));
    sharedDecision = d;
    sharedDecisionTime = now;

    CatalystLog.log("Numbers/Assist", mode.name());
    CatalystLog.log("Numbers/Shared/HeadingOwner", d.headingOwner());
    CatalystLog.log("Numbers/Shared/Authority", d.authority());
    CatalystLog.log("Numbers/Shared/Reason", d.reason());
    CatalystLog.log("Numbers/Shared/TranslationOwner", d.translationOwner());
    CatalystLog.log("Numbers/Shared/AccelLimitMps2", Double.isFinite(accel) ? accel : -1.0);
    CatalystLog.log("Numbers/Shared/DecelLimitMps2", Double.isFinite(decel) ? decel : -1.0);
    CatalystLog.log("Numbers/Shared/ReversalReanchored", reanchored);
    CatalystLog.log("Numbers/Shared/RetainedSpeedBeforeAnchorMps", retainedSpeed);
    CatalystLog.log("Numbers/Shared/MeasuredSpeedMps", Math.hypot(measuredX, measuredY));
    CatalystLog.log("Numbers/Shared/NativeVelocityAgeSeconds", nativeAge);
    CatalystLog.log("Numbers/Shared/PhysicsAccelMps2", launchLimit);
    CatalystLog.log("Numbers/Shared/AskedSpeedMps", Math.hypot(asked[0], asked[1]));
    CatalystLog.log("Numbers/Shared/FaceTravel", faceTravelHeld);
    CatalystLog.log("Numbers/Shared/FaceTargetDeg", faceTravelHeld ? Math.toDegrees(faceTravelTarget) : Double.NaN);
    CatalystLog.log("Numbers/Shared/HeadingRampSeconds", shared.config().rampSeconds);
    CatalystLog.log("Numbers/Shared/FaceRequestedRateRadps", d.headingOwner().equals("FACE") ? d.omega() : 0.0);
    CatalystLog.log("Numbers/Shared/FaceRateFeedbackTrusted", Double.isFinite(faceYawRate));
    CatalystLog.log("Numbers/Shared/PivotForwardM", pivot);
  }

  /** A retained zero-speed frame must never authorize the driver-aimed shuttle fallback. */
  private frc.robot.drive.ShuttleMotion freshShuttleMotion() {
    var measured = drivetrain.getStateCopy();
    return frc.robot.drive.ShuttleMotion.observe(drivetrain.isOdometryValid(),
        com.ctre.phoenix6.Utils.getCurrentTimeSeconds() - measured.Timestamp,
        measured.Velocity.vx, measured.Velocity.vy, freshFaceYawRate());
  }

  /** No blocking CAN read: damping uses fresh cached gyro rate, or native simulated motion. */
  private double freshFaceYawRate() {
    if (RobotBase.isSimulation()) {
      var nativeState = drivetrain.getStateCopy();
      double age = com.ctre.phoenix6.Utils.getCurrentTimeSeconds() - nativeState.Timestamp;
      double rate = nativeState.Velocity.omega;
      return Double.isFinite(age) && age >= 0 && age <= .10 && Double.isFinite(rate) ? rate : Double.NaN;
    }
    var signal = drivetrain.getPigeon2().getAngularVelocityZWorld();
    double age = signal.getTimestamp().getLatency();
    double rate = signal.getValueAsDouble();
    return signal.getStatus().isOK() && signal.getTimestamp().isValid()
        && Double.isFinite(age) && age >= 0 && age <= .10 && Double.isFinite(rate)
        ? Math.toRadians(rate) : Double.NaN;
  }

  private double aimKpValue() {
    return NumbersTunables.knob(aimKp.get(NumbersTunables.AIM_KP_DEFAULT), 0.0, 15.0, NumbersTunables.AIM_KP_DEFAULT);
  }

  private double aimMaxRateValue() {
    return NumbersTunables.knob(aimMaxRate.get(NumbersTunables.AIM_MAX_RATE_DEFAULT), 0.5, 10.0,
        NumbersTunables.AIM_MAX_RATE_DEFAULT);
  }

  private boolean hopperRangeBelow(double thresholdMeters) {
    var distance = hopperCanRange.getDistance();
    double latency = distance.getTimestamp().getLatency();
    boolean fresh = distance.getStatus().isOK() && Double.isFinite(latency)
        && latency >= 0.0 && latency <= 0.25;
    return HopperFuelSensor.belowThreshold(frc.robot.config.DSOptions.USE_CANRANGE.get(),
        hopperCanRange.isConnected(), fresh, distance.getValueAsDouble(), thresholdMeters);
  }

  /** One cached range frame supplies both validity and occupancy for autonomous completion. */
  private HopperFuelSensor.Occupancy hopperOccupancy() {
    var distance = hopperCanRange.getDistance();
    double latency = distance.getTimestamp().getLatency();
    boolean fresh = distance.getStatus().isOK() && Double.isFinite(latency)
        && latency >= 0.0 && latency <= 0.25;
    double threshold = Math.clamp(fuelAboardBelowMeters.getDouble(FUEL_ABOARD_BELOW_METERS), 0.0, 0.8);
    return HopperFuelSensor.occupancy(frc.robot.config.DSOptions.USE_CANRANGE.get(),
        hopperCanRange.isConnected(), fresh, distance.getValueAsDouble(), threshold);
  }

  private boolean fuelAboard() {
    return hopperRangeBelow(Math.clamp(
        fuelAboardBelowMeters.getDouble(FUEL_ABOARD_BELOW_METERS), 0.0, 0.8));
  }

  /** CANrange can observe a hopper clearing, but cannot count individual balls in a stream. */
  private void countShots() {
    RobotManagerState state = robotManager.getState();
    boolean shooting = state == RobotManagerState.SCORE || state == RobotManagerState.FEED
        || state == RobotManagerState.FALLBACK_SCORE || state == RobotManagerState.FALLBACK_FEED
        || state == RobotManagerState.FORCE_SCORE;
    boolean sensorValid = hopperRangeBelow(Double.MAX_VALUE);
    shots.update(sensorValid && fuelAboard(), sensorValid && shooting);
    CatalystLog.log("Numbers/Hopper/ClearsThisMatch", (double) shots.shots());
    CatalystLog.log("Numbers/Hopper/RangeValid", sensorValid);
    CatalystLog.log("Numbers/Shots/ThisMatch", 0.0); // Retain the dashboard key without false precision.
    CatalystLog.log("Numbers/Shots/Valid", false);
    CatalystLog.log("Numbers/Shots/Source", "HopperBulkOccupancy");
  }

  /**
   * An auto shot: the robot held where it is while the aim turns it onto the hub, for 581's SHOOT
   * window - {@code minSeconds}, then until the hopper has stopped shooting, {@code maxSeconds} at
   * most. Empty bulk-sensor readings can finish a volley only after actual feeding has met its
   * minimum; preparation and readiness pauses cannot masquerade as an already-empty volley.
   * Missing CANrange feedback and RPM/aim pauses keep a loaded bounded volley available.
   */
  CatalystCommand aimedShot(double minSeconds, double maxSeconds) {
    return aimedShot(minSeconds, maxSeconds, null);
  }

  /**
   * As {@link #aimedShot(double, double)}, closing on {@code target} when the cameras show the robot
   * stopped short of it (see {@link frc.robot.autos.VolleyCreep}); null holds the robot where it is.
   */
  CatalystCommand aimedShot(double minSeconds, double maxSeconds,
      java.util.function.Supplier<org.wpilib.math.geometry.Translation2d> target) {
    double[] start = new double[1];
    AutoVolleyCompletion completion = new AutoVolleyCompletion();
    frc.robot.autos.VolleyCreep creep = new frc.robot.autos.VolleyCreep();
    return drive.run(() -> {
          double[] v = creep.velocity(drive.getPose().getTranslation(), target == null ? null : target.get());
          boolean creeping = v[0] != 0 || v[1] != 0;
          // The aim takes this as the path's velocity and still turns the robot onto the hub.
          autoShotVelocity = creeping ? v : null;
          CatalystLog.log("Numbers/Auto/VolleyCreeping", creeping);
          if (!aiming.drive(drivetrain)) {
            if (creeping) drive.driveFieldAbsolute(v[0], v[1], 0.0);
            else drive.driveRobotCentric(0.0, 0.0, 0.0);
          }
        })
        .beforeStarting(() -> {
          start[0] = Timer.getTimestamp();
          completion.reset();
          creep.reset();
        })
        .finallyDo(interrupted -> autoShotVelocity = null)
        .untilTrue(() -> {
          boolean feeding = switch (hopperManager.getState()) {
            case SCORE, SCORE_AND_INTAKE, FEED, FEED_AND_INTAKE -> true;
            default -> false;
          };
          // Desktop has no physical Fuel plant: retain its existing simulated occupancy window.
          boolean simulated = RobotBase.isSimulation();
          var occupancy = simulated
              ? new HopperFuelSensor.Occupancy(true, hopperManager.isShotUnfinished())
              : hopperOccupancy();
          return completion.finished(Timer.getTimestamp(), start[0], minSeconds, maxSeconds,
              feeding, occupancy.valid(), occupancy.present());
        })
        .withName("Aimed shot");
  }

  /** Within this of the hub bearing and turning slower than this, the preset preload may fire. */
  static final double PRESET_AIM_TOLERANCE_DEG = 2.5;
  static final double PRESET_AIM_SETTLED_RADPS = .6;
  /**
   * How long the preload waits for a camera fix before aiming on the start mark alone. The flywheel
   * takes about as long to come up from rest, so the wait costs nothing when a hub tag is in view.
   */
  static final double PRESET_CAMERA_WAIT_S = 1.2;

  /**
   * The preload from the start ({@link frc.robot.autos.RoutineStep.PresetShot}): the robot turns its
   * shooter onto the hub and fires as a force shot at the shot table's setting for the pose's own
   * distance. It aims on the camera: from the start the shooter faces the hub, and every accepted fix
   * moves the pose, so the heading and distance follow the hub as seen, before and during the volley.
   * Without a fix within {@link #PRESET_CAMERA_WAIT_S} it aims on the start mark. It never waits for
   * the camera-qualified score gates, only for the flywheel and hood (RobotManager's force-shot
   * readiness) and the heading. At least {@code minSeconds} of feeding, then until the hopper is
   * clear, {@code maxSeconds} at most.
   */
  CatalystCommand presetShot(double minSeconds, double maxSeconds) {
    double[] start = new double[1];
    boolean[] asked = new boolean[1];
    AutoVolleyCompletion completion = new AutoVolleyCompletion();
    return drive.run(() -> {
          Pose2d pose = drive.getPose();
          var hub = red() ? frc.robot.field.RebuiltField.RED_HUB_CENTER : frc.robot.field.RebuiltField.BLUE_HUB_CENTER;
          double distance = pose.getTranslation().getDistance(hub);
          double want = Math.atan2(hub.getY() - pose.getY(), hub.getX() - pose.getX())
              + frc.robot.aiming.ShotAim.SHOOTER_FACING_RAD;
          double error = Math.IEEEremainder(want - pose.getRotation().getRadians(), 2 * Math.PI);
          drive.driveFieldAbsolute(0.0, 0.0, Math.clamp(5.0 * error, -4.0, 4.0));
          robotManager.setAutoWarmupDistanceMeters(distance);
          robotManager.setForceScoreDistanceMeters(distance);
          double now = Timer.getTimestamp();
          // A fix accepted since this shot began: the camera has placed the robot against the hub.
          boolean cameraAimed = localization.secondsSinceFix(now) < now - start[0];
          boolean aimSettled = cameraAimed || now - start[0] >= PRESET_CAMERA_WAIT_S;
          boolean onHub = Math.abs(Math.toDegrees(error)) <= PRESET_AIM_TOLERANCE_DEG
              && Math.abs(drive.getYawRateRadPerSec()) <= PRESET_AIM_SETTLED_RADPS;
          CatalystLog.log("Numbers/Auto/PresetShotAimSource", cameraAimed ? "CAMERA" : "START MARK");
          if (onHub && aimSettled && !asked[0]) {
            asked[0] = true;
            robotManager.holdForceShoot(true);
          }
          CatalystLog.log("Numbers/Auto/PresetShotDistanceM", distance);
          CatalystLog.log("Numbers/Auto/PresetShotAimErrorDeg", Math.toDegrees(error));
          CatalystLog.log("Numbers/Auto/PresetShotFiring", asked[0]);
        })
        .beforeStarting(() -> {
          start[0] = Timer.getTimestamp();
          asked[0] = false;
          completion.reset();
          // Spin up for this distance while turning; outside the trench zone the hood may rise.
          robotManager.setAutoWarmupClearForHood(true);
          robotManager.warmupScoreRequest();
        })
        .untilTrue(() -> {
          boolean feeding = switch (hopperManager.getState()) {
            case SCORE, SCORE_AND_INTAKE, FEED, FEED_AND_INTAKE -> true;
            default -> false;
          };
          var occupancy = RobotBase.isSimulation()
              ? new HopperFuelSensor.Occupancy(true, hopperManager.isShotUnfinished())
              : hopperOccupancy();
          return completion.finished(Timer.getTimestamp(), start[0], minSeconds, maxSeconds,
              feeding, occupancy.valid(), occupancy.present());
        })
        .finallyDo(interrupted -> {
          robotManager.holdForceShoot(false);
          robotManager.setForceScoreDistanceMeters(Double.NaN);
          robotManager.setAutoWarmupClearForHood(false);
          drive.driveFieldAbsolute(0.0, 0.0, 0.0);
        })
        .withName("Preset preload shot");
  }

  /** Cached native attitude must be valid and recent before a normal shot leaves a bump. */
  private double freshChassisAngle(boolean pitch) {
    var signal = pitch ? pigeon.getPigeon().getPitch() : pigeon.getPigeon().getRoll();
    // Phoenix's desktop model has no physical bump; tests can supply its simulated attitude.
    if (RobotBase.isSimulation()) return signal.getValueAsDouble();
    double age = signal.getTimestamp().getLatency();
    return signal.getStatus().isOK() && Double.isFinite(age) && age >= 0 && age <= .25
        ? signal.getValueAsDouble() : Double.NaN;
  }

  /** Missing/stale accelerometer data is unknown, rather than a fabricated zero acceleration. */
  /** Motion status is a cached measurement, never a perpetual certificate of validity. */
  private boolean motionUsable() {
    var motion = physics.motion();
    double age = Timer.getTimestamp() - motion.timestampSeconds();
    return motion.usable() && Double.isFinite(age) && age >= 0 && age <= .10;
  }

  private boolean freshVisionAimUsable() {
    if (!(RobotState.isTeleop() || RobotState.isAutonomous()) || !frc.robot.config.DSOptions.USE_TAG_LIMELIGHTS.get()
        || !vision.isSeeded()) return false;
    var nativeState = drivetrain.getStateCopy();
    return freshVisionAimUsable(nativeState.Pose,
        com.ctre.phoenix6.Utils.getCurrentTimeSeconds() - nativeState.Timestamp,
        Math.hypot(nativeState.Velocity.vx, nativeState.Velocity.vy), Timer.getTimestamp(),
        physics.motion().faultTimestampSeconds());
  }

  /** Eligibility is evaluated on the same native snapshot that supplies the aiming measurement. */
  private boolean freshVisionAimUsable(Pose2d pose, double age, double speed, double now, double faultTime) {
    return frc.robot.localization.CameraShotEligibility.canAim(freshVisionShot,
        RobotState.isTeleop(), RobotState.isAutonomous(),
        frc.robot.config.DSOptions.USE_TAG_LIMELIGHTS.get(), vision.isSeeded() && shootingHeadingReferenced(),
        drivetrain.isOdometryValid(), pose, now, age, speed, faultTime);
  }

  private boolean freshVisionScoreUsable() {
    if (!freshVisionAimUsable()) return false;
    var nativeState = drivetrain.getStateCopy();
    return freshVisionShot.canScore(Timer.getTimestamp(),
        com.ctre.phoenix6.Utils.getCurrentTimeSeconds()-nativeState.Timestamp,
        Math.hypot(nativeState.Velocity.vx,nativeState.Velocity.vy),
        freshFaceYawRate(),physics.motion().faultTimestampSeconds());
  }

  private boolean shootingHeadingReferenced() {
    return RobotBase.isSimulation() || headingContinuity.referenced();
  }

  /**
   * Wheels carry the pose across a bump. In CAMIS Q12 a camera fix landed 15 cm sideways at the
   * ramp base and the auto, believing it was off its lane, beached; a tilted chassis also skews tags.
   */
  private boolean visionHeldForBump() {
    double tilt = robotManager.chassisInclinationDeg();
    return frc.robot.autos.AutoRoutines.bumpEngaged() || Double.isFinite(tilt) && tilt > 3.0;
  }

  private boolean shootingPoseHealthy() {
    return shootingHeadingReferenced() && (localization.healthy() && shotMotionUsable()
        || freshVisionAimUsable() || autonomousReturnShotPoseUsable());
  }

  private boolean shootingPoseTrustworthy() {
    return autoShotVisionReady() && shootingHeadingReferenced() && (localization.trustworthy() && shotMotionUsable()
        || freshVisionScoreUsable() || autonomousReturnShotPoseUsable());
  }

  /**
   * Teleop shots aim on the camera-anchored pose with valid drivetrain odometry. Physics Core's
   * stricter motion certificate stayed unusable for 61 of 64 s on 2026-10-30 and held shots;
   * autonomous keeps requiring it.
   */
  private boolean shotMotionUsable() {
    return motionUsable() || RobotState.isTeleop() && drivetrain.isOdometryValid();
  }

  /** Auto may prespin/aim on wheels, but feeds only with a recently accepted field-tag position.
   * Any mapped tag on any of the three cameras counts. A 1.5-second carry bridges brief dropouts;
   * the existing RPM, hood, aiming and physical-clearance terms still apply.
   */
  private boolean autoShotVisionReady() {
    if (!RobotState.isAutonomous() || RobotBase.isSimulation()) return true;
    double age = Timer.getTimestamp() - acceptedNativeVisionCaptureSeconds;
    return frc.robot.config.DSOptions.USE_TAG_LIMELIGHTS.get()
        && Double.isFinite(age) && age >= 0
        && age <= frc.robot.localization.FreshVisionShot.CARRY_SECONDS;
  }

  /** Standard wheel/gyro shooting after the known autonomous return checkpoint.
   * Inertial-model warnings are advisory here; teleop still uses its existing qualification.
   * Aim, RPM, hood, hub activity, tilt and normal transport readiness remain authoritative.
   */
  private boolean autonomousReturnShotPoseUsable() {
    if (!RobotState.isAutonomous() || !shootingHeadingReferenced()
        || !robotManager.autonomousReturnClear() || !drivetrain.isOdometryValid()) return false;
    var nativeState = drivetrain.getStateCopy();
    double age = com.ctre.phoenix6.Utils.getCurrentTimeSeconds() - nativeState.Timestamp;
    Pose2d pose = nativeState.Pose;
    return Double.isFinite(age) && age >= 0 && age <= .035
        && pose != null && Double.isFinite(pose.getX()) && Double.isFinite(pose.getY())
        && Double.isFinite(pose.getRotation().getRadians())
        && pose.getX() >= 0 && pose.getX() <= frc.robot.field.RebuiltField.FIELD_LENGTH_X
        && pose.getY() >= 0 && pose.getY() <= frc.robot.field.RebuiltField.FIELD_WIDTH_Y
        && Double.isFinite(nativeState.Velocity.vx) && Double.isFinite(nativeState.Velocity.vy)
        && Double.isFinite(freshFaceYawRate());
  }

  private double lastNativeMotionTimestamp = Double.NEGATIVE_INFINITY;
  // Test fixtures can remove ideal absolute observations to exercise wheelspin/no-tag faults.
  boolean useIdealSimMotionTruth = true;
  private Pose2d lastSimPhysicsPose;
  private Translation2d lastSimPhysicsVelocity;
  private double lastSimPhysicsTimestamp = Double.NaN;

  /** Native simulation has no accelerometer plant: use its actual plant velocity derivative. */
  private Translation2d simulatedPhysicsAcceleration(Pose2d pose, ChassisVelocities velocity, double timestamp) {
    Translation2d current = new Translation2d(velocity.vx, velocity.vy).rotateBy(pose.getRotation());
    double dt = timestamp - lastSimPhysicsTimestamp;
    Translation2d acceleration = lastSimPhysicsVelocity != null && dt > 0 && dt <= .10
        ? current.minus(lastSimPhysicsVelocity).div(dt).rotateBy(pose.getRotation().unaryMinus()) : null;
    lastSimPhysicsPose = pose;
    lastSimPhysicsVelocity = current;
    lastSimPhysicsTimestamp = timestamp;
    physicsAccelerationFresh = acceleration != null;
    return acceleration;
  }

  private Translation2d freshPhysicsAcceleration() {
    return freshPhysicsAcceleration(drivetrain.getState().Timestamp);
  }

  private Translation2d freshPhysicsAcceleration(double nativeTimestamp) {
    Translation2d acceleration = pigeon.getLevelLinearAcceleration(.035, .02).orElse(null);
    // IMU signals agreeing with each other is insufficient: compare them with the native wheel
    // frame on Phoenix's SAME clock. These getters use the already-refreshed cache, no CAN wait.
    var device = pigeon.getPigeon();
    double[] times = {
        device.getAccelerationX(false).getTimestamp().getTime(),
        device.getAccelerationY(false).getTimestamp().getTime(),
        device.getAccelerationZ(false).getTimestamp().getTime(),
        device.getGravityVectorX(false).getTimestamp().getTime(),
        device.getGravityVectorY(false).getTimestamp().getTime(),
        device.getGravityVectorZ(false).getTimestamp().getTime()};
    double oldest = nativeTimestamp, newest = nativeTimestamp;
    for (double time : times) {
      if (!Double.isFinite(time)) { acceleration = null; break; }
      oldest = Math.min(oldest, time);
      newest = Math.max(newest, time);
    }
    physicsAccelerationFresh = acceleration != null && Double.isFinite(nativeTimestamp)
        && newest - oldest <= .02;
    return physicsAccelerationFresh ? acceleration : null;
  }

  /** Independent ideal plant observations belong before any simulated command consumes motion. */
  private void observeIdealSimMotion() {
    if (RobotBase.isSimulation() && useIdealSimMotionTruth) {
      // The desktop native model has no slip/contact plant. Its coherent plant frame is ideal
      // simulated truth, through the SAME independent-observation seams as real external sensors.
      // Fault tests inject measurements without this adapter, rather than fake a fix every loop.
      double capture = lastSimPhysicsTimestamp;
      double age = Timer.getTimestamp() - capture;
      if (lastSimPhysicsPose != null && Double.isFinite(age) && age >= 0 && age <= .035) {
        boolean acceptedVelocity = physics.observe(new frc.lib.catalyst.physics.observation.VelocityObservation(
            lastSimPhysicsVelocity, capture, .01, "SIM_NATIVE_IDEAL"));
        if (!acceptedVelocity) return; // A duplicate/stale/rejected observation cannot rebase position.
        if (lastSimPhysicsPose.getTranslation().getDistance(physics.motion().pose().getTranslation()) > .25) {
          // Known ideal plant truth repairs a large shadow error through the same validated
          // reanchor seam as real vision. This never labels real wheel odometry as independent.
          physics.resetMotion(lastSimPhysicsPose);
        }
        physics.observe(PoseObservation.of(lastSimPhysicsPose, capture, "SIM_NATIVE_IDEAL"));
        localization.recordFix(capture, 0.0);
      }
    }
  }

  /**
   * Localization, the hub-tag mode and shot steadiness, once a loop before the aim, so the manager's
   * pose and motion gates read current inputs.
   */
  private void updateLocalization() {
    double now = Timer.getTimestamp();
    if (physicsAccelerationFresh) {
      Translation2d a = physics.state().fieldAcceleration();
      steadiness.add(a.getX(), a.getY());
    }
    Pose2d pose = physics.motion().pose();
    boolean onField = pose.getX() >= -0.5 && pose.getX() <= Constants.FIELD_LENGTH_M + 0.5
        && pose.getY() >= -0.5 && pose.getY() <= Constants.FIELD_WIDTH_M + 0.5;
    // Simulation has no cameras and its pose is the truth: a perfect fix every loop, so simulation
    // runs the pipelines the field does. UseTagLimelights off still reads LOST, which is how a test
    // verifies normal shooting waits for a usable pose.
    boolean groundTruth = RobotBase.isSimulation();
    if (groundTruth || vision.isSeeded()) {
      posePlaced = true;
    }
    CatalystLog.log("Numbers/Localization/PosePlaced", posePlaced);
    var analysis = physics.analyze();
    var physicsHealth = physics.health();
    var physicsQuality = physics.quality();
    analysis.lastCollision().ifPresent(event -> {
      localization.recordDisturbance(event.timestampSeconds());
      freshVisionShot.invalidateBefore(event.timestampSeconds());
    });
    if(analysis.isDisturbed()) freshVisionShot.invalidateCarryBefore(now);
    if(!robotManager.chassisLevelForShot()
        || !frc.robot.config.DSOptions.USE_TAG_LIMELIGHTS.get()) freshVisionShot.invalidateBefore(now);
    var motion = physics.motion();
    if (motion.requiresAbsoluteFix()) {
      localization.recordDisturbance(motion.faultTimestampSeconds());
      freshVisionShot.invalidateBefore(motion.faultTimestampSeconds());
    }
    Translation2d measured = motion.fieldVelocity();
    // Physical disturbances arrive through analysis.isDisturbed() and collision/fault events above.
    // Physics Core's motion certificate stayed unusable for all of CAMIS Q6 teleop after one bump in
    // auto, and as an input here it held localization DEGRADED for the whole match.
    boolean unsafeMotion = !drivetrain.isOdometryValid();
    // Normal commanded acceleration is a transient shot-steadiness gate, not evidence that the
    // absolute pose was lost. Invalidate anchors on unexplained motion/traction loss instead.
    LocalizationStatus.Level level = localization.update(now,
        frc.robot.config.DSOptions.USE_TAG_LIMELIGHTS.get(), groundTruth || vision.isSeeded(), onField,
        analysis.isDisturbed() || unsafeMotion, pose.getX(), pose.getY(), measured.getNorm(),
        physicsAccelerationFresh && physicsHealth.isHealthy() && physicsHealth.sampleAgeSeconds() >= 0.0
            && physicsHealth.sampleAgeSeconds() <= .25,
        physicsQuality.translationStdDevMeters());
    RobotManagerState state = robotManager.getState();
    // Hub tags take priority whenever they are in view, not only while scoring: the pose the robot
    // drives and aims from then has one source. Whether the robot warms up is the assist level's.
    boolean shotSoon = robotManager.shotLikelySoon();
    hubTags.update(true, frc.robot.config.DSOptions.USE_HUB_TAG_MODE.get(), red());
    CatalystLog.log("Numbers/Shot/LikelySoon", shotSoon);

    CatalystLog.log("Numbers/Localization/Level", level.name());
    CatalystLog.log("Numbers/Localization/ScoringUsable", shootingPoseTrustworthy());
    CatalystLog.log("Numbers/Shot/PoseSource", freshVisionAimUsable()
        ? (freshVisionShot.usingCarry(now)?"CAMERA_ODOMETRY":"FRESH_VISION")
        : autonomousReturnShotPoseUsable() ? "AUTO_WHEEL_GYRO"
        : motionUsable() ? "PHYSICS" : "UNAVAILABLE");
    CatalystLog.log("Numbers/Shot/AutoWheelGyroFallback", autonomousReturnShotPoseUsable());
    CatalystLog.log("Numbers/Shot/AutoVisionReady", autoShotVisionReady());
    CatalystLog.log("Numbers/Shot/AutoVisionAgeSeconds",
        Timer.getTimestamp() - acceptedNativeVisionCaptureSeconds);
    CatalystLog.log("Numbers/Shot/CameraCarryAgeSeconds", freshVisionShot.carryAgeSeconds(now));
    CatalystLog.log("Numbers/Shot/CameraCarryTravelMeters", freshVisionShot.carryTravelMeters());
    CatalystLog.log("Numbers/Shot/FreshVisionCapture", freshVisionShot.captureStatus());
    var shotNative = drivetrain.getStateCopy();
    CatalystLog.log("Numbers/Shot/FreshVisionBlocker", freshVisionShot.scoreBlocker(now,
        com.ctre.phoenix6.Utils.getCurrentTimeSeconds()-shotNative.Timestamp,
        Math.hypot(shotNative.Velocity.vx,shotNative.Velocity.vy),freshFaceYawRate(),
        physics.motion().faultTimestampSeconds()));
    CatalystLog.log("Numbers/Localization/Why", localization.why());
    CatalystLog.log("Numbers/Localization/SecondsSinceFix",
        Math.min(localization.secondsSinceFix(now), 999.0));
    CatalystLog.log("Numbers/Localization/CarryTravelMeters", localization.carryTravelMeters());
    CatalystLog.log("Numbers/Localization/PhysicsStdDevMeters", physicsQuality.translationStdDevMeters());
    CatalystLog.log("Numbers/Localization/PhysicsDisturbed", analysis.isDisturbed());
    CatalystLog.log("Numbers/Localization/PhysicsAccelerationFresh", physicsAccelerationFresh);
    CatalystLog.log("Numbers/Shot/AccelerationMps2", steadiness.magnitude());
  }

  /**
   * The aim, once a loop before RobotManager: where the robot is and what the driver asks, then the
   * distances RobotManager reads the shooter's and the hood's tables at - the aim's, to the led goal,
   * while it aims, else the robot's own.
   */
  private void updateAim() {
    ShotAim shot = aiming.shotAim();
    shot.tracker().config()
        .kP(NumbersTunables.knob(aimKp.get(NumbersTunables.AIM_KP_DEFAULT), 0.0, 15.0,
            NumbersTunables.AIM_KP_DEFAULT))
        .maxRateRadps(NumbersTunables.knob(aimMaxRate.get(NumbersTunables.AIM_MAX_RATE_DEFAULT), 0.5, 10.0,
            NumbersTunables.AIM_MAX_RATE_DEFAULT) * driverSpeedScale());
    shot.setExitBehindM(NumbersTunables.knob(aimExit.get(ShotAim.EXIT_BEHIND_M), 0.0, 0.5, ShotAim.EXIT_BEHIND_M));

    // Phoenix updates asynchronously: rotate measured robot-relative motion using the heading
    // from that same native frame, rather than combining separate pose and velocity snapshots.
    double now = Timer.getTimestamp();
    var motion = physics.motion();
    var nativeState = drivetrain.getStateCopy();
    double nativeAge = com.ctre.phoenix6.Utils.getCurrentTimeSeconds() - nativeState.Timestamp;
    // Camera qualification decides whether aiming/scoring is trusted, not which motion clock
    // drives the estimator. A transient camera rejection must not discard fresh wheel/gyro
    // measurements or continually reset the moving-shot reference between two motion bases.
    boolean freshNative = drivetrain.isOdometryValid() && Double.isFinite(nativeAge)
        && nativeAge >= 0 && nativeAge <= .035 && shootingPoseHealthy();
    Pose2d pose = freshNative ? nativeState.Pose : motion.pose();
    double age = freshNative ? nativeAge : now - motion.timestampSeconds();
    Translation2d fieldVelocity = freshNative
        ? new Translation2d(nativeState.Velocity.vx, nativeState.Velocity.vy).rotateBy(pose.getRotation())
        : motion.fieldVelocity();
    // Keep control time current. Project only a fresh, coherent measurement across its known age;
    // never extend pose trust or use wheel omega as a replacement for a missing gyro.
    double gyroRate = freshFaceYawRate();
    var sample = frc.robot.aiming.AimMotionSample.project(pose, fieldVelocity, gyroRate, age,
        freshNative ? .035 : .10, freshNative || motion.usable());
    String source = sample.valid() ? freshNative ? "NATIVE_WHEEL_GYRO" : "PHYSICS" : "UNAVAILABLE";
    if (!source.equals(aimMotionSource)) shot.tracker().measurementBasisChanged();
    aimMotionSource = source;
    CatalystLog.log("Numbers/Aim/MotionSource", source);
    CatalystLog.log("Numbers/Aim/MeasurementAgeSeconds", age);
    CatalystLog.log("Numbers/Aim/MeasurementProjected", sample.valid());
    double[] asked = driverFieldVelocity();
    aiming.updateMeasuredMotion(now, robotManager.getState(), red(), sample.x(), sample.y(),
        sample.headingRad(), gyroRate, asked[0], asked[1], sample.robotVx(), sample.robotVy(),
        freshNative ? nativeState.Timestamp : motion.timestampSeconds());
    var trackedAim = shot.tracker().aim();
    CatalystLog.log("Numbers/Aim/ZeroMotionConfirmed", shot.active() && shot.tracker().measuredZeroMotionConfirmed());
    CatalystLog.log("Numbers/Aim/ReferenceRateRadps", shot.active() ? shot.tracker().referenceRateRadps() : Double.NaN);
    CatalystLog.log("Numbers/Aim/BallisticRateRadps", shot.active() && trackedAim != null ? trackedAim.rateRadps() : Double.NaN);
    // From a pose nothing has placed, no distance: RobotManager keeps its own (2.79 m to the hub),
    // which is the shot to make from a known spot when the robot does not know where it is.
    double scoring = aiming.scoringDistanceM();
    // Teleop prespin keeps the last usable calculated shot (or the existing boot default) while
    // tags/odometry are untrusted.
    if (posePlaced && (motionUsable() || freshNative) && Double.isFinite(scoring)
        && (!RobotState.isTeleop() || shootingPoseHealthy())) {
      robotManager.setScoringDistanceMeters(scoring);
    }
    double feeding = aiming.feedingDistanceM();
    // A fresh trusted distance includes bounded odometry carry; a camera heartbeat is not needed.
    // Explicitly invalidate it when unavailable so Y uses its documented fixed-distance fallback,
    // rather than silently reusing a stale range from a different part of the field.
    if (posePlaced && (motionUsable() || freshNative) && shootingPoseHealthy()
        && sample.valid() && Double.isFinite(feeding) && feeding > 0) {
      robotManager.setFeedingDistanceMeters(feeding);
    } else {
      robotManager.setFeedingDistanceMeters(Double.NaN);
    }
  }

  /**
   * The velocity teleop is sending, on the field in the Blue Alliance's frame, m/s - the sticks after
   * the shared control and the acceleration limit; nothing outside teleop. This shapes driving;
   * ballistic compensation separately uses measured chassis motion.
   */
  private double[] driverFieldVelocity() {
    double[] auto = autoShotVelocity;
    if (auto != null && RobotState.isEnabled()) {
      // An autonomous shot on the move: the path's velocity stands where the sticks' would.
      return auto;
    }
    if (!RobotState.isTeleop() || !RobotState.isEnabled()) {
      return new double[] {0.0, 0.0};
    }
    return sharedVelocity;
  }

  /** The plain intake button, held: the intake comes out and runs. Let go, it stops and stays out. */
  void holdIntake(boolean held) {
    intakeHeld = held && !defend;
    updateIntakeReachCombo();
    intakeChanged();
  }

  /** Either press order works; only the LT collection button selects a temporary reach. */
  private void updateIntakeReachCombo() {
    if (RobotState.isTeleop() && !defend) {
      hopperManager.requestIntakeReach(intakeHeld,
          driver.getGamepad().getButton(org.wpilib.driverstation.Gamepad.Button.LEFT_STICK),
          driver.getGamepad().getButton(org.wpilib.driverstation.Gamepad.Button.RIGHT_STICK));
    }
  }

  /** An intake button went down or up: the intake is out from the first press until it is retracted. */
  private void intakeChanged() {
    if (intakeWanted()) {
      intakeRestsIn = false;
    }
    hopperManager.setDriverWantsIntake(intakeWanted());
    hopperManager.setOperatorWantsStow(intakeRestsIn);
    updateBoost();
  }

  /** The intake runs while either of its buttons is down. */
  private boolean intakeWanted() {
    return !defend && (intakeHeld || faceTravelHeld || intakeOverdriveHeld || boostHeld);
  }

  /** D-pad up: pull the intake in. It stays in until an intake button asks for it. */
  void retractIntake() {
    intakeRestsIn = true;
    hopperManager.setOperatorWantsStow(true);
  }

  /** RB is held boosted collection, with all driving at 70% of normal. */
  void holdBoost(boolean held) {
    boostHeld = held;
    intakeChanged();
  }

  private double driverSpeedScale() { return RobotState.isTeleop() && boostHeld && !defend ? .70 : 1.0; }

  private void syncIntakeBoost() {
    boolean boosted = RobotState.isTeleop() && (boostHeld || intakeOverdriveHeld) && !defend;
    intake.setDriverBoost(boosted);
    boolean shot = robotManager.getState() != frc.robot.managers.RobotManagerState.IDLE;
    power.setPrioritizeIntake(boosted && !shot);
    CatalystLog.log("Numbers/Driver/IntakeBoostHeld", boosted);
    CatalystLog.log("Numbers/Driver/ModeSpeedScale", driverSpeedScale());
  }

  /** RB never requests drive turbo; only defend does. Current protections still win. */
  private void updateBoost() {
    overdriveHeld = defend;
    syncIntakeBoost();
  }

  /**
   * Defend mode: the intake in, every mechanism stopped and deaf to its buttons, the drive given the
   * battery. For playing defence, where anything sticking out or spinning is a liability and the
   * drivetrain wants everything.
   */
  void setDefend(boolean on) {
    setDefend(on, true);
  }

  /** Defend mode, with the intake pulled in ({@code retract}) or left where it is. */
  void setDefend(boolean on, boolean retract) {
    defend = on;
    robotManager.setDefending(on);
    if (on) {
      intakeHeld = false;
      faceTravelHeld = false;
      faceTravelTarget = Double.NaN;
      hopperManager.setDriverWantsIntake(false);
      hopperManager.setDriverWantsEject(false);
      robotManager.holdShoot(false);
      robotManager.holdScore(false);
      robotManager.holdShuttle(false);
      robotManager.holdForceShoot(false);
      robotManager.holdManualShuttle(false);
      robotManager.endUnjam();
      robotManager.idleRequest();
      if (retract) {
        retractIntake();
      }
    }
    updateBoost();
  }

  /**
   * Intake overdrive, held: the intake runs and the power manager gives it the current the other
   * mechanisms give up (581's PRIORITIZE_INTAKE), for a pile that stalls the rollers. No button of its
   * own since 2026-10-07; kept for the simulation tests. RB now collects directly.
   */
  void holdIntakeOverdrive(boolean held) {
    intakeOverdriveHeld = held;
    power.setPrioritizeIntake(held);
    hopperManager.setDriverWantsIntake(intakeWanted());
  }

  /**
   * What the pad delivers, for the pit check: whether the Driver Station sends this pad's trigger axes
   * at all, and what they read. Shoot and intake are on them.
   */
  private void publishPad() {
    var hid = driver.getHID().getHID();
    boolean triggers = driver.triggersAvailable();
    CatalystLog.log("Numbers/DriverStation/Profile", DriverStationCompatibility.profile());
    CatalystLog.log("Numbers/DriverStation/ControllerOverride",
        System.getProperty("numbers.niController", "auto"));
    CatalystLog.log("Numbers/Driver/ControllerLayout", driver.layout());
    CatalystLog.log("Numbers/Driver/PadConnected", hid.isConnected());
    CatalystLog.log("Numbers/Driver/TriggersSeen", triggers);
    CatalystLog.log("Numbers/Driver/LeftTrigger", triggers ? driver.getLeftTrigger() : -1.0);
    CatalystLog.log("Numbers/Driver/RightTrigger", triggers ? driver.getRightTrigger() : -1.0);
  }

  /**
   * Intake and face, held: the intake runs and the robot's intake end turns to wherever the left stick
   * points (updateSharedControl's FACE proposal). The driver's LB.
   */
  void holdIntakeFacing(boolean held) {
    faceTravelHeld = held && !defend;
    // Each press starts from the stick, not from where the last press left off.
    faceTravelTarget = Double.NaN;
    intakeChanged();
  }

  /** The overdrive button: the driver's RB, and the simulation tests. */
  void holdOverdrive(boolean held) {
    overdriveHeld = held;
  }

  /** On the red alliance, by Catalyst's alliance source. */
  static boolean red() {
    return frc.lib.catalyst.util.RobotState.isRed();
  }

  /** The four wheels from the centre, m, front-left, front-right, back-left, back-right (x forward, y left). */
  private static double[][] wheelPositions() {
    double x = Constants.Chassis.MODULE_X_IN * 0.0254;
    double y = Constants.Chassis.MODULE_Y_IN * 0.0254;
    return new double[][] {{x, y}, {x, -y}, {-x, y}, {-x, -y}};
  }

  /**
   * The power manager's channels: every motor of every load, followers included (SupplyLimits), and
   * the four drive motors - the steer motors keep their own limit.
   */
  private Map<PowerManager.Load, PowerManager.Channel> powerChannels() {
    Map<PowerManager.Load, PowerManager.Channel> m = new EnumMap<>(PowerManager.Load.class);
    var flywheel = shooter.getMechanism();
    PowerManager.Channel primary = SupplyLimits.of(flywheel.getPrimaryMotor());
    m.put(PowerManager.Load.SHOOTER, flywheel.getSecondaryMotor() == null ? primary : amps -> {
      primary.applySupplyLimit(amps);
      SupplyLimits.of(flywheel.getSecondaryMotor()).applySupplyLimit(amps);
    });
    // Not while the rollers are not on the robot (their ids are still the plan's): each write to a
    // motor that is not there waits 0.1 s for it, and the feeder's, the conveyor's and the drive's
    // limits, written after it, arrived a fifth of a second late at the start of every shot.
    if (!Constants.isPlaceholder("Mechanisms.INTAKE_LEFT")) {
      m.put(PowerManager.Load.INTAKE, SupplyLimits.of(intake.getMechanism().getMotor()));
    }
    var deployMotors = deploy.getMechanism().getDifferentialMechanism();
    m.put(PowerManager.Load.DEPLOY, SupplyLimits.of(deployMotors.getLeader(), deployMotors.getFollower()));
    m.put(PowerManager.Load.HOOD, SupplyLimits.of(hood.getMechanism().getMotor()));
    m.put(PowerManager.Load.FEEDER, SupplyLimits.of(feeder.getMechanism().getMotor()));
    m.put(PowerManager.Load.CONVEYOR, SupplyLimits.of(conveyor.getMechanism().getMotor()));
    TalonFX[] driveMotors = new TalonFX[4];
    for (int i = 0; i < driveMotors.length; i++) {
      driveMotors[i] = drivetrain.getModule(i).getDriveMotor();
    }
    m.put(PowerManager.Load.DRIVE, SupplyLimits.of(driveMotors));
    return m;
  }

  private static DriverProfile buildProfile(DriverProfile.Curve curve, double deadband, double maxSpeed) {
    return DriverProfile.builder().deadband(deadband).curve(curve).maxSpeed(maxSpeed).build();
  }

  /**
   * The live driver feel, once a loop: rebuild the profile when Driver/Deadband, Driver/SpeedCap or
   * Driver/Curve has changed. Written from any NetworkTables client, so each is made safe first.
   */
  private void applyDriverFeel() {
    double deadband = NumbersTunables.knob(stickDeadband.get(Constants.Driving.DEADBAND), 0.0, 0.3,
        Constants.Driving.DEADBAND);
    double cap = NumbersTunables.knob(speedCap.get(Constants.Driving.MAX_SPEED), 0.2, 1.0,
        Constants.Driving.MAX_SPEED);
    DriverProfile.Curve curve = parseCurve(curveEntry.get(), profile.curve());
    DriverProfile current = profile;
    if (deadband != current.deadband() || cap != current.maxSpeed() || curve != current.curve()) {
      profile = buildProfile(curve, deadband, cap);
    }
  }

  private static DriverProfile.Curve parseCurve(String name, DriverProfile.Curve fallback) {
    try {
      return DriverProfile.Curve.valueOf(name.trim().toUpperCase());
    } catch (RuntimeException e) {
      return fallback;
    }
  }

  // ---------------------------------------------------------------- rumble

  private double buzzStrength() {
    return rumbleStrength.get(1.0);
  }

  /** Buzz for {@code event}, unless its switch is off. */
  private void buzz(Rumble event, RumbleEvents.Pattern pattern, RumbleEvents.Channel channel) {
    if (rumbleOn.get(event).get(true)) {
      rumble.fire(pattern, channel);
    }
  }

  /** Buzz on each rising edge of {@code trigger}, with the event's switch. */
  private void buzzOn(Trigger trigger, Rumble event, RumbleEvents.Pattern pattern, RumbleEvents.Channel channel) {
    trigger.onTrue(Commands.runOnce(() -> buzz(event, pattern, channel)).ignoringDisable(true)
        .withName("rumble: " + event.label()));
  }

  private static Map<Rumble, BooleanEntry> rumbleSwitches() {
    Map<Rumble, BooleanEntry> m = new EnumMap<>(Rumble.class);
    for (Rumble r : Rumble.values()) {
      m.put(r, NetworkTableInstance.getDefault().getBooleanTopic(r.key()).getEntry(true));
    }
    return m;
  }

  /**
   * 581's bindings, both pads. Called from the Drive op mode's start so they belong to it: Commands
   * v3 scopes a binding to the op mode that made it and reaps it at the switch, where one made at
   * construction would be global and outlive every mode.
   *
   * <p>Game actions call manager REQUEST methods (edge or level), never subsystems directly.
   *
   * @param driving false while the drive guard refuses: the X-brake is left unbound then, since it
   *     commands the steer motors
   */
  void bindControls(boolean driving) {
    // One driver, one Xbox pad. The map is the driver's own keybind sheet of 2026-10-07; the card is
    // docs/controller-map and docs/DRIVE_TEAM.md. On the 2027 Driver Station a pad reports the SDL
    // gamepad layout CommandGamepad names: A = south face, B = east, X = west, Y = north, View =
    // back, Menu = start, the D-pad as buttons, LT / RT as axes 4 and 5.
    defend = false;
    boostHeld = false;
    robotManager.setDefending(false);
    intake.setDriverBoost(false);
    // The intake rests where it was left: in at power-on, and out after an auto that used it. Pulled
    // in as teleop began, it came back on a hopper full of the auto's Fuel.
    intakeRestsIn = hopperManager.operatorWantsStow();

    // View: reset heading - forward becomes where the robot faces now. It also clears what the shared
    // control holds: a held heading is a number in the old frame.
    driver.back().onTrue(drive.resetHeading().then(runOnceIgnoringDisable(() -> {
      recordHeadingReference("DRIVER RESET");
      physics.resetMotion(drive.getPose());
      freshVisionShot.invalidateBefore(Timer.getTimestamp());
      resetSharedControl();
    })));
    if (driving) {
      // X: X-brake while held. Teleop's one drive command is the drivetrain's default, so it is back
      // the moment this ends.
        driver.faceLeft().whileTrue(drive.xBrake());
    }
    // RB held: boosted collection plus 70% normal translation/rotation. Release restores normal.
    driver.rightBumper()
        .onTrue(runOnceIgnoringDisable(() -> holdBoost(true)))
        .onFalse(runOnceIgnoringDisable(() -> holdBoost(false)));

    // LT: intake while held. The intake stays out when it is let go; D-pad up pulls it in.
    driver.leftTrigger(Constants.Driving.TRIGGER_PRESSED)
        .onTrue(runOnceIgnoringDisable(() -> holdIntake(true)))
        .onFalse(runOnceIgnoringDisable(() -> holdIntake(false)));
    // Stick clicks select extra reach while LT is held; release keeps it for this deployment.
    driver.rightStick().onTrue(runOnceIgnoringDisable(this::updateIntakeReachCombo));
    driver.leftStick().onTrue(runOnceIgnoringDisable(this::updateIntakeReachCombo));
    // LB: intake and face while held - the intake runs and the intake end follows the left stick.
    driver.leftBumper()
        .onTrue(runOnceIgnoringDisable(() -> holdIntakeFacing(true)))
        .onFalse(runOnceIgnoringDisable(() -> holdIntakeFacing(false)));
    // D-pad up: retract the intake. It stays in until an intake button brings it out again.
    driver.dpadUp().onTrue(runOnceIgnoringDisable(this::retractIntake));
    // D-pad left: eject while held.
    driver.dpadLeft()
        .onTrue(runOnceIgnoringDisable(() -> hopperManager.setDriverWantsEject(!defend)))
        .onFalse(runOnceIgnoringDisable(() -> hopperManager.setDriverWantsEject(false)));

    // The shots. Every one runs only while its button is down (RobotManager.endUnheldRequest), so
    // both edges go to the level methods: there is no stop button, letting go is the stop. The unjam
    // below is the exception, a timed tap.
    // Re-read all three buttons on either edge so the manual shuttle chord wins in either press
    // order. RT and Y alone retain tracked shooting; D-pad right alone retains the close force shot.
    // Y + D-pad right is a stationary, driver-aimed shuttle when field localization is unavailable.
    var shootButton = driver.rightTrigger(Constants.Driving.TRIGGER_PRESSED);
    var shuttleButton = driver.faceUp();
    var forceButton = driver.dpadRight();
    Runnable updateShots = () -> updateShotHolds(
        shootButton.getAsBoolean(), shuttleButton.getAsBoolean(), forceButton.getAsBoolean());
    shootButton.onTrue(runOnceIgnoringDisable(updateShots)).onFalse(runOnceIgnoringDisable(updateShots));
    shuttleButton.onTrue(runOnceIgnoringDisable(updateShots)).onFalse(runOnceIgnoringDisable(updateShots));
    forceButton.onTrue(runOnceIgnoringDisable(updateShots)).onFalse(runOnceIgnoringDisable(updateShots));
    // B: unjam, a tap. It runs for a short time (Driver/UnjamTapSeconds) and stops by itself; the
    // one thing on the pad that runs with no button down.
      driver.faceRight().onTrue(runOnceIgnoringDisable(() -> {
      if (!defend) {
        robotManager.tapUnjam(NumbersTunables.knob(
            unjamTap.get(Constants.Driving.UNJAM_TAP_S), 0.2, 3.0, Constants.Driving.UNJAM_TAP_S));
      }
    }));
    // A: defend mode, on and off. On: the intake comes in, every mechanism stops and stays stopped,
    // and the drive gets the battery.
    // Only while enabled: switched on with the robot disabled, nothing shows it, and the robot then
    // ignores every other button.
      driver.faceDown().onTrue(runOnceIgnoringDisable(() -> {
      if (RobotState.isEnabled()) {
        setDefend(!defend);
      }
    }));

    // Things worth feeling. Each has its own switch under /Catalyst/Numbers/Rumble/.
    buzzOn(new Trigger(() -> robotManager.getState() == frc.robot.managers.RobotManagerState.SCORE),
        Rumble.SHOOTING, RumbleEvents.Pattern.DOUBLE_TAP, RumbleEvents.Channel.DRIVER);
    buzzOn(new Trigger(hopperManager::isFull), Rumble.HOPPER_FULL, RumbleEvents.Pattern.SHORT,
        RumbleEvents.Channel.DRIVER);
    buzzOn(new Trigger(brownout::atRisk), Rumble.BROWNOUT, RumbleEvents.Pattern.LONG, RumbleEvents.Channel.DRIVER);
    buzzOn(constraints.tipRiskHigh(), Rumble.TIP_RISK, RumbleEvents.Pattern.LONG, RumbleEvents.Channel.DRIVER);
    buzzOn(RobotSafety.trippedTrigger(), Rumble.SAFETY_TRIP, RumbleEvents.Pattern.LONG, RumbleEvents.Channel.DRIVER);
    if (!driving) {
      buzz(Rumble.DRIVE_REFUSED, RumbleEvents.Pattern.LONG, RumbleEvents.Channel.DRIVER);
    }
  }

  private static Command runOnceIgnoringDisable(Runnable action) {
    return Commands.runOnce(action).ignoringDisable(true);
  }

  void updateShotHolds(boolean shoot, boolean shuttle, boolean force) {
    boolean manualShuttle = shuttle && force && !defend;
    if (!force) {
      forceShotNeedsRelease = false;
    } else if (manualShuttle) {
      forceShotNeedsRelease = true;
    }
    // Drop the manual pipeline before restoring a still-held single button: normal feed requests
    // intentionally refuse to replace an active fallback shot.
    if (!manualShuttle) {
      robotManager.holdManualShuttle(false);
    }
    // RT is hub-only. Dedicated Y/force requests own the shot while held; releasing one may
    // restore a still-held RT as a fresh normal-score request, never a silent zone-based shuttle.
    robotManager.holdShoot(false);
    robotManager.holdScore(shoot && !shuttle && !force && !defend);
    robotManager.holdShuttle(shuttle && !manualShuttle && !defend);
    // Releasing Y after a shuttle must stop, rather than turn the remaining D-pad press into a
    // close hub shot. The driver must release and press D-pad right again to request that shot.
    robotManager.holdForceShoot(force && !forceShotNeedsRelease && !manualShuttle && !defend);
    if (manualShuttle) {
      robotManager.holdManualShuttle(true);
    }
  }


  // ---------------------------------------------------------------- bring-up

  /**
   * A bring-up mode has started.
   *
   * @param pauseManagers stop the managers' loop and leave every mechanism neutral, so nothing spins
   *     that the mode did not ask for - 581's managers warm-idle the shooter whenever the robot is
   *     enabled, and while the mechanism ids are still a plan, "the shooter" may be something else
   * @param holdDrivetrain keep the drivetrain uncommanded and coasting (Find motor, Zero wheels)
   */
  void enterBringUp(boolean pauseManagers, boolean holdDrivetrain) {
    if (pauseManagers) {
      managersPaused = true;
      shooter.idle();
      intake.idle();
      conveyor.idle();
      feeder.idle();
      // Neutral, not the hood's 13 deg: a hood mid-homing would otherwise keep pushing into its stop.
      hood.getMechanism().getMotor().stop();
      deploy.idle();
    }
    setup.holdForMode(holdDrivetrain);
  }

  /** The bring-up mode has ended: the managers and the drivetrain are the robot's again. */
  void exitBringUp() {
    setup.holdForMode(false);
    managersPaused = false;
  }

  /** A known camera/auto/manual field reference supersedes any restart record. */
  void recordHeadingReference(String source) {
    headingContinuity.authoritative(source, com.ctre.phoenix6.Utils.getCurrentTimeSeconds());
  }

  /** Alliance changes operator perspective; they never rotate an established Blue-field heading. */
  private void updateHeadingContinuity() {
    if (RobotBase.isSimulation()) return;
    var nativeFrame = drivetrain.getStateCopy();
    double age = com.ctre.phoenix6.Utils.getCurrentTimeSeconds() - nativeFrame.Timestamp;
    var uptime = drivetrain.getPigeon2().getUpTime(); // Refresh cached CAN data; no wait-for-update.
    double uptimeAge = uptime.getTimestamp().getLatency();
    boolean fresh = drivetrain.isOdometryValid() && Double.isFinite(age) && age >= 0 && age <= .035
        && uptime.getStatus().isOK() && uptime.getTimestamp().isValid()
        && Double.isFinite(uptimeAge) && uptimeAge >= 0 && uptimeAge <= .25;
    boolean gyroReset = headingGyroReset.getAsBoolean();
    if (!headingResetBaselineEstablished) {
      // The first arriving reset-status frame establishes a baseline, not a reset in this process.
      // Cross-process restoration still separately proves continuity with the fresh gyro uptime.
      if (fresh) headingResetBaselineEstablished = true;
      gyroReset = false;
    }
    var frame = new HeadingContinuity.Frame(com.ctre.phoenix6.Utils.getMonotonicTimeSeconds(),
        nativeFrame.Timestamp, nativeFrame.Pose.getRotation().getRadians(),
        nativeFrame.RawHeading.getRadians(), uptime.getValueAsDouble(), fresh, gyroReset);
    if (frame.gyroReset()) headingContinuity.invalidate();
    if (!headingContinuity.referenced() && !RobotState.isEnabled() && vision.isSeeded()) {
      // An enabled-first seed retained the unreferenced gyro heading. Ask for an independent MT1
      // seed now that disabled, rather than blessing MT2's own externally supplied heading.
      vision.reseed();
    }
    var restored = headingContinuity.tryRestore(frame);
    if (restored.isPresent()) {
      Pose2d next = new Pose2d(nativeFrame.Pose.getTranslation(),
          org.wpilib.math.geometry.Rotation2d.fromRadians(restored.getAsDouble()));
      drive.resetPose(next);
      physics.resetMotion(next);
      freshVisionShot.invalidateBefore(Timer.getTimestamp());
      resetSharedControl();
      recordHeadingReference("SAME-BOOT RESTORE");
    }
    headingContinuity.request(headingRestartRequest.getString(""), frame);
    CatalystLog.log("Numbers/Heading/Referenced", headingContinuity.referenced());
    CatalystLog.log("Numbers/Heading/Status", headingContinuity.status());
    NetworkTableInstance.getDefault().getEntry(HeadingContinuity.NT + "RestartAck")
        .setString(headingContinuity.acknowledgment());
  }

  /** Find motor: the id on /Catalyst/Numbers/Setup/FindMotorId, read when the mode starts. */
  CatalystCommand findMotor() {
    int id = (int) Math.round(findMotorId.get(FIND_MOTOR_ID_DEFAULT));
    // The drivetrain and the shooter each have a default command that would command the motor
    // being probed; requiring them stops both for the length of the run.
    return finder.command(id, drive, shooter.getMechanism());
  }

  /**
   * Zero wheels here: the wheels are lined up by hand, straight ahead with the bevel gears on the
   * robot's left, and every CANcoder is made to read zero. Allowed while enabled only because this
   * mode holds the drivetrain uncommanded for as long as it runs.
   */
  CatalystCommand zeroWheelsHere() {
    return Commands.of("Zero wheels here", coroutine -> {
      // A quarter second of hold first, so no steer loop is still acting when the encoders are read.
      waitFor(coroutine, 0.25, () -> false);
      setup.zeroWheels(true);
    }, drive);
  }

  /**
   * Wheel directions, on blocks: forward, then left, then turning left, a second and a half each at a
   * walking pace, robot-centric. {@code /Catalyst/Numbers/Setup/WheelDirections} says what every wheel
   * should be doing right now; a wheel that disagrees has its drive inversion wrong.
   */
  CatalystCommand wheelDirections() {
    String key = "Numbers/Setup/WheelDirections";
    double[][] steps = {{0.5, 0, 0}, {0, 0.5, 0}, {0, 0, 1.0}};
    String[] says = {
      "FORWARD: every wheel straight ahead, the tops of all four rolling toward the front",
      "LEFT: every wheel pointing left, the tops rolling toward the robot's left",
      "TURNING LEFT: every wheel square to the centre, as if spinning counter-clockwise seen from above"
    };
    return Commands.of("Wheel directions", coroutine -> {
      for (int s = 0; s < steps.length; s++) {
        CatalystLog.log(key, says[s]);
        System.out.println("[Numbers] Wheel directions - " + says[s]);
        double start = Timer.getTimestamp();
        while (Timer.getTimestamp() - start < 1.5) {
          drive.driveRobotCentric(steps[s][0], steps[s][1], steps[s][2]);
          coroutine.yield();
        }
        CatalystLog.log(key, "pause");
        start = Timer.getTimestamp();
        while (Timer.getTimestamp() - start < 1.0) {
          drive.driveRobotCentric(0, 0, 0);
          coroutine.yield();
        }
      }
      CatalystLog.log(key, "done");
    }, drive).finallyDo(() -> drive.driveRobotCentric(0, 0, 0));
  }

  /** Spin in place for a few turns and publish the wheel radius the odometry implies. */
  CatalystCommand wheelRadiusCalibration() {
    return WheelRadiusCalibration.builder(drive)
        .currentWheelRadius(TunerConstants.kWheelRadius.in(Meters))
        .driveBaseRadius(Constants.Chassis.DRIVE_BASE_RADIUS_M)
        .rotations(3)
        .build();
  }

  /**
   * Measure the drive current at which the wheels break traction (see {@link SlipCurrentMeasurement}):
   * the front bumper squarely against a wall, the modules straight, the drive voltage ramped until a
   * wheel slips. It owns the drivetrain while it runs, publishes under
   * /Catalyst/Calibration/SlipCurrent/ (where Console shows calibrations), and leaves the drive at
   * 0 V however it ends. Ported from Catalyst X1.
   */
  CatalystCommand slipCurrentCalibration() {
    NetworkTable nt = NetworkTableInstance.getDefault()
        .getTable("Catalyst").getSubTable("Calibration").getSubTable("SlipCurrent");
    return Commands.of("Slip current", coroutine -> {
      SlipCurrentMeasurement m = new SlipCurrentMeasurement();
      int n = NumbersDrivetrain.MODULE_NAMES.length;
      StatusSignal<?>[] current = new StatusSignal<?>[n];
      for (int i = 0; i < n; i++) {
        current[i] = drivetrain.getModule(i).getDriveMotor().getStatorCurrent();
      }
      // The stator current arrives a few times a second by default; the ramp needs it every loop.
      BaseStatusSignal.setUpdateFrequencyForAll(100, current);
      nt.getEntry("Status").setString("running");
      for (String key : new String[] {"SlipAmps", "RecommendedAmps"}) {
        nt.getEntry(key).setDouble(Double.NaN);
      }
      nt.getEntry("Result").setString("");
      nt.getEntry("Snippet").setString("");
      double volts = 0.0;
      while (!m.done()) {
        drivetrain.setControl(sysIdRequest.withVolts(volts));
        coroutine.yield();
        BaseStatusSignal.refreshAll(current);
        var state = drivetrain.getState();
        double[] speed = new double[n];
        double[] amps = new double[n];
        for (int i = 0; i < n; i++) {
          speed[i] = state.ModuleVelocities[i].velocity;
          amps[i] = current[i].getValueAsDouble();
        }
        volts = m.step(Timer.getTimestamp(), speed, amps);
        nt.getEntry("Volts").setDouble(m.volts());
        nt.getEntry("PeakAmps").setDouble(m.peakAmps());
      }
      drivetrain.setControl(sysIdRequest.withVolts(0.0));
      if (m.phase() == SlipCurrentMeasurement.Phase.SLIPPED) {
        String wheel = NumbersDrivetrain.MODULE_NAMES[m.slipWheel()];
        nt.getEntry("SlipAmps").setDouble(m.slipAmps());
        nt.getEntry("RecommendedAmps").setDouble(m.recommendedAmps());
        nt.getEntry("Result").setString(String.format("Wheels slip at %.0f A (%s first): set %.0f A",
            m.slipAmps(), wheel, m.recommendedAmps()));
        nt.getEntry("Snippet").setString(String.format(
            "kSlipCurrent = Amps.of(%.0f); // measured %.1f A at the %s wheel",
            m.recommendedAmps(), m.slipAmps(), wheel));
        nt.getEntry("Status").setString("done");
      } else {
        nt.getEntry("Status").setString("stopped: " + m.reason());
      }
    }, drive).finallyDo(cancelled -> {
      // A cancelled coroutine is abandoned, not unwound (a disable, a new op mode): nothing after its
      // last yield runs. Phoenix would keep applying the last ramp voltage, and would again on the next
      // enable until another request replaced it - so the drive is set to 0 V here, on every way out.
      drivetrain.setControl(sysIdRequest.withVolts(0.0));
      if (cancelled) {
        nt.getEntry("Status").setString("stopped: cancelled before a wheel slipped");
      }
    });
  }

  /**
   * Zero the hood here: a person's word that it is fully down on its stop right now. For after it has
   * been moved with the robot off, or after it stalled. Nothing is driven into the stop to check.
   */
  CatalystCommand homeHood() {
    return homing("Zero hood here", hood::markDownHere, hood::hasHomed,
        "the hood's zero is here: fully down, 11 deg",
        "the hood took no zero: is its travel being measured (Setup/MeasureTravel)?");
  }

  /** Zero the intake here: a person's word that it is fully stowed right now. */
  CatalystCommand homeDeploy() {
    return homing("Zero intake here", deploy::markStowedHere, deploy::hasHomed,
        "the intake's zero is here: fully stowed. It extends as soon as the hopper asks",
        "the intake took no zero: is its travel being measured (Setup/MeasureTravel)?");
  }

  private CatalystCommand homing(String name, Runnable arm, BooleanSupplier homed, String ok, String failed) {
    return Commands.of(name, coroutine -> {
      arm.run();
      waitFor(coroutine, 5.0, homed);
      String result = "[Numbers] " + name + ": " + (homed.getAsBoolean() ? ok : failed);
      System.out.println(result);
      CatalystLog.log("Numbers/Setup/Homing", result);
      AlertManager.getInstance().info("Numbers", result);
    });
  }

  private static void waitFor(Coroutine coroutine, double seconds, BooleanSupplier done) {
    double start = Timer.getTimestamp();
    while (Timer.getTimestamp() - start < seconds && !done.getAsBoolean()) {
      coroutine.yield();
    }
  }

  /** Every Talon FX the robot drives, through the object that drives it - for the Find motor mode. */
  private List<TalonFX> allTalons() {
    List<TalonFX> talons = new ArrayList<>();
    for (int i = 0; i < 4; i++) {
      talons.add(drivetrain.getModule(i).getDriveMotor());
      talons.add(drivetrain.getModule(i).getSteerMotor());
    }
    for (var motor : List.of(intake.getMechanism().getMotor(), conveyor.getMechanism().getMotor(),
        feeder.getMechanism().getMotor(), hood.getMechanism().getMotor(), shooter.getMechanism().getPrimaryMotor())) {
      talons.add(motor.getTalonFX());
      talons.addAll(motor.getFollowerTalonFXs());
    }
    talons.add(deploy.getMechanism().getDifferentialMechanism().getLeader());
    talons.add(deploy.getMechanism().getDifferentialMechanism().getFollower());
    return talons;
  }

  // ---------------------------------------------------------------- self-reporting

  /**
   * The spec sheet: name, code version and build, frame, height, battery. A fact that is still a
   * placeholder is left off - the sheet cannot tell a guess from a measurement, and Console shows
   * whatever is on it as fact - so the swerve modules (which carry the ratios) join it once the
   * ratios are measured, and the bumpers once they are.
   */
  private void publishIdentity() {
    RobotIdentity.Builder identity = RobotIdentity.named(Constants.ROBOT_NAME)
        .robotCodeVersion(Constants.CODE_VERSION)
        .robotCodeBuild(BuildInfo.COMMIT + (BuildInfo.DIRTY ? " (dirty)" : ""))
        .frameMeters(Constants.Chassis.FRAME_LENGTH_IN * 0.0254, Constants.Chassis.FRAME_WIDTH_IN * 0.0254)
        .heightMeters(Constants.Chassis.HEIGHT_M)
        .battery(Constants.Chassis.BATTERY);
    if (!Constants.isPlaceholder("Chassis.BUMPER_THICKNESS_IN")) {
      identity.bumperThicknessMeters(Constants.Chassis.BUMPER_THICKNESS_IN * 0.0254);
    }
    boolean ratiosMeasured = Constants.placeholderEntries().stream()
        .noneMatch(e -> e.kind() == Placeholders.Kind.DRIVE_CALIBRATION);
    if (ratiosMeasured) {
      identity.swerveModules(TunerConstants.FrontLeft, TunerConstants.FrontRight,
          TunerConstants.BackLeft, TunerConstants.BackRight);
    }
    if (pdh != null) {
      // No channel map: which channel feeds what is wiring nobody has written down yet.
      identity.power(pdh);
    }
    identity.publish();
  }

  /**
   * Vision: 581's three tag cameras through VisionSubsystem, MegaTag2 fed from the drivetrain's yaw,
   * with Catalyst X1's pose sink. The drivetrain fuses every accepted position exactly as Phoenix
   * would, and Physics Core observes the same pose so its localisation quality reflects vision. The
   * heading comes from the gyro, never from a tag - a tag seen at a steep angle hands the pose an
   * arbitrary heading and field-centric forward swings with it (X1, 2026-09-14) - which is 581's
   * choice too (their vision heading standard deviation is 999).
   *
   * <p>The follow-up that finishes vision owns what is not here: 581's hub-tag filtering, their
   * standard-deviation curve and trust factor, and the ground camera.
   */
  private VisionConfig visionConfig() {
    VisionConfig.Builder config = VisionConfig.builder();
    for (Constants.Vision.Camera camera : Constants.Vision.ALL) {
      config.addCamera(newTagCamera(camera));
    }
    return config
        .seedFromVision(true)
        .poseSink(new VisionPoseSink() {
          @Override
          public Pose2d getPose() {
            return drive.getPose();
          }

          @Override
          public ChassisVelocities getChassisSpeeds() {
            return drive.getChassisSpeeds();
          }

          @Override
          public double getYawRateRadPerSec() {
            // Camera spin rejection must use the gyro, not slipping wheel kinematics.
            return drive.getYawRateRadPerSec();
          }

          @Override
          public void addVisionMeasurement(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs) {
            // The pit switch: vision off fuses nothing, and localization reads LOST.
            if (!frc.robot.config.DSOptions.USE_TAG_LIMELIGHTS.get()) {
              return;
            }
            if (visionHeldForBump()) {
              CatalystLog.log("Numbers/Vision/HeldForBump", timestamp);
              return;
            }
            // A tag seen but not placeable reads as the field's centre; never fuse it.
            if (LocalizationStatus.isUnplaceable(pose.getX(), pose.getY())) {
              CatalystLog.log("Numbers/Localization/RejectedUnplaceable", Timer.getTimestamp());
              return;
            }
            // How far the fix lands from where the drivetrain thought it was when the frame was
            // taken - not now, or a robot at speed reads its own motion as disagreement.
            Pose2d then = drive.samplePoseAt(timestamp).orElse(drive.getPose());
            double disagreement = pose.getTranslation().getDistance(then.getTranslation());
            drive.addVisionMeasurement(pose, timestamp,
                VecBuilder.fill(stdDevs.get(0, 0), stdDevs.get(1, 0), NO_VISION_HEADING));
            acceptedNativeVisionCaptureSeconds = timestamp;
            // A shot in either mode may use fresh qualified native fixes and checked wheel motion while the
            // motion observer is uncertain. Its bounded shot-only carry never repairs autonomous path odometry.
            freshVisionShot.recordCamera(timestamp,pose.getX(),pose.getY(),disagreement,
                Math.hypot(stdDevs.get(0,0),stdDevs.get(1,0))/Math.sqrt(2));
            // The independent shadow pose uses capture-time correction weighted by the actual
            // camera uncertainty. Its gyro heading is never replaced by a single tag frame.
            var cameraObservation = new PoseObservation(pose, timestamp,
                Math.hypot(stdDevs.get(0, 0), stdDevs.get(1, 0)) / Math.sqrt(2), "vision");
            // Only the actual qualified camera path supplies recovery evidence. The ideal SIM
            // adapter and ordinary confidence observations cannot populate this window.
            physics.observeRecoveryPose(cameraObservation);
            double agreement = acceptedShadowVisionAgreement(physics, cameraObservation, disagreement);
            if (!Double.isFinite(agreement)) {
              CatalystLog.log("Numbers/Localization/RejectedShadowFix", timestamp);
              return; // Native fusion ran; rejected shadow evidence cannot certify guarded/no-tag motion.
            }
            // Both estimates agree at capture time; weighting must not erase the original error.
            localization.recordFix(timestamp, agreement);
            acceptedShotFixCaptureSeconds = timestamp;
            acceptedShotFixAgrees = agreement <= localization.config().trustedAgreementM;
          }

          // Seeding and re-anchoring replace the pose outright - heading included only while
          // disabled. A heading that jumped under a driving robot would swing field-centric forward
          // under the driver's thumbs; the driver's View button still resets it.
          @Override
          public void resetPose(Pose2d pose, double timestamp) {
            Pose2d next = RobotState.isEnabled()
                ? new Pose2d(pose.getTranslation(), drive.getPose().getRotation())
                : pose;
            if (!frc.robot.config.DSOptions.USE_TAG_LIMELIGHTS.get()
                || LocalizationStatus.isUnplaceable(pose.getX(), pose.getY())) {
              return;
            }
            drive.resetPose(next);
            acceptedNativeVisionCaptureSeconds = timestamp;
            physics.resetMotion(next);
            if (!RobotState.isEnabled()) recordHeadingReference("VISION");
            freshVisionShot.invalidateBefore(Timer.getTimestamp());
            freshVisionShot.recordCamera(timestamp,next.getX(),next.getY(),0,.05);
            physics.observe(PoseObservation.of(next, timestamp, "vision-seed"));
            localization.recordFix(timestamp, 0.0);
            acceptedShotFixCaptureSeconds = timestamp;
            acceptedShotFixAgrees = true;
          }
        })
        .fieldDimensions(Constants.FIELD_LENGTH_M, Constants.FIELD_WIDTH_M)
        // Trust in a tag fix: Catalyst's base x (1 + d^2 x scaling), divided by the tags seen.
        // Catalyst's own default (0.5, 1.0) trusts a 3 m tag about 200x less than 581 does
        // (0.01 d^0.8), and a pose that barely listens to vision drifts off after every hit.
        .baseXYStdDev(Constants.Vision.XY_STD_DEV_BASE)
        .xyDistanceScaling(Constants.Vision.XY_STD_DEV_DISTANCE_SCALING)
        .maxAcceptableDistance(2.0)
        // 581 drops tag fixes while turning faster than 100 deg/s. Catalyst takes rad/s.
        .rejectDuringSpin(Math.toRadians(100.0))
        .cameraHotCelsius(Constants.Vision.CAMERA_HOT_CELSIUS)
        .build();
  }

  /** Native fusion and the actual aiming pose must agree with the SAME accepted capture. */
  static double acceptedShadowVisionAgreement(PhysicsCore core, PoseObservation observation,
      double nativeDisagreementMeters) {
    var previous = core.lastAcceptedShadowPoseFix();
    if (!Double.isFinite(nativeDisagreementMeters) || nativeDisagreementMeters < 0) return Double.NaN;
    // A faulted shadow estimate rejects every fix beyond its 1 m outlier gate. In the 2026-10-31
    // CAMIS Q6 log it drifted 1.07 m in auto and then rejected all 8089 teleop fixes, although
    // they landed 0.09 m (median) from the native pose they correct. Only a healthy shadow vetoes.
    if (!core.observe(observation)) return core.motion().usable() ? Double.NaN : nativeDisagreementMeters;
    if (!core.gyroWheelOdometryControlsMotion()) return nativeDisagreementMeters;
    var accepted = core.lastAcceptedShadowPoseFix();
    if (accepted.isEmpty() || accepted.get().timestampSeconds() != observation.timestampSeconds()
        || previous.isPresent() && accepted.get() == previous.get())
      return Double.NaN;
    return Math.max(nativeDisagreementMeters, accepted.get().innovationMeters());
  }

  /** Explicit fused MegaTag2 policy; a primary 2D tag/tx never supplies the robot's shot bearing. */
  static frc.lib.catalyst.subsystems.vision.LimelightSource newTagCamera(Constants.Vision.Camera camera) {
    CatalystLog.log("Numbers/Vision/" + camera.name() + "/RequestedPoseMode", "MegaTag2");
    String path = "Numbers/Cameras/" + camera.name() + "/";
    CatalystLog.log(path + "Role", camera.role());
    CatalystLog.log(path + "Address", camera.address());
    CatalystLog.log(path + "StreamUrl", camera.streamUrl());
    return new frc.lib.catalyst.subsystems.vision.LimelightSource(camera.name(), camera.mount(), true);
  }

  /** Measured frame freshness is separate from an accepted pose or a configured stream URL. */
  private void publishCameraHealth() {
    var summary = vision.health();
    if (summary == null) return;
    for (var report : summary.reports()) {
      String path = "Numbers/Cameras/" + report.name() + "/";
      double age = report.secondsSinceFrame().orElse(Double.NaN);
      CatalystLog.log(path + "Connected", report.connected());
      CatalystLog.log(path + "Health", report.state().name());
      CatalystLog.log(path + "FreshKnown", Double.isFinite(age));
      CatalystLog.log(path + "Fresh", report.connected() && Double.isFinite(age) && age >= 0 && age <= .25);
      CatalystLog.log(path + "FrameAgeSeconds", age);
    }
  }

  /**
   * The System check mode: every device answering, battery up, cameras publishing, no drivetrain
   * placeholder left. Read-only and advisory: it takes no subsystem requirements, moves nothing and
   * does not pause managers. Results under /Catalyst/SystemCheck/, where Console reads them.
   */
  CatalystCommand systemCheck() {
    return checks.run().beforeStarting(AdvisoryPreflight::run)
        .withName("System check");
  }

  /** Whether the hopper CANrange answers, for the system check. */
  boolean hopperSensorConnected() {
    return hopperCanRange.isConnected();
  }

  // ---------------------------------------------------------------- the drive guard

  /** The guard's answer for {@code use}, as of now. */
  DriveGuard.Verdict guard(DriveGuard.Use use) {
    return DriveGuard.check(use, Constants.placeholderEntries(), RobotBase.isReal());
  }

  /**
   * {@code routine} if the drivetrain may be used this way, else a command that moves nothing and
   * says why, loudly. Built when the op mode starts, so a wheel zeroed a minute ago counts.
   */
  Command guarded(String name, DriveGuard.Use use, Supplier<? extends Command> routine) {
    DriveGuard.Verdict v = guard(use);
    if (!v.allowed()) {
      return Commands.runOnce(() -> refuse(name, v)).withName(name + " (refused)");
    }
    if (!v.blocking().isEmpty()) {
      System.out.println("[Numbers] " + v.message());
    }
    return routine.get();
  }

  /** Say, everywhere a person might be looking, that the drivetrain refused and why. */
  private void refuse(String what, DriveGuard.Verdict v) {
    String text = "[Numbers] " + what + " refused. " + v.message();
    DriverStationErrors.reportError(text, false);
    System.out.println(text);
    CatalystLog.log("Numbers/DriveGuard/LastRefusal", what + ": " + v.message());
  }

  /**
   * Re-decide the guard and republish the placeholders whenever the list has changed: at boot, and
   * when a setup mode measures something. Cheap otherwise - one size check a loop.
   */
  private void refreshGuard() {
    int count = Constants.PLACEHOLDERS.size();
    if (count == guardedPlaceholderCount) {
      return;
    }
    guardedPlaceholderCount = count;
    publishPlaceholders();
    driveVerdict = guard(DriveGuard.Use.DRIVE);
    calibrateVerdict = guard(DriveGuard.Use.CALIBRATE);
    CatalystLog.log("Numbers/DriveGuard/DriveAllowed", driveVerdict.allowed());
    CatalystLog.log("Numbers/DriveGuard/CalibrateAllowed", calibrateVerdict.allowed());
    CatalystLog.log("Numbers/DriveGuard/Blocking", driveVerdict.blocking().toArray(new String[0]));
    CatalystLog.log("Numbers/DriveGuard/Message", driveVerdict.message());
    // Stable text: AlertManager clears by exact message, so the detail lives on the topics above.
    String alert = "Drivetrain held still: drivetrain constants are placeholders - see /Catalyst/Numbers/DriveGuard";
    if (driveVerdict.allowed()) {
      AlertManager.getInstance().clearError("Drivetrain", alert);
    } else {
      AlertManager.getInstance().error("Drivetrain", alert);
    }
  }

  /**
   * Every constant still holding a placeholder, under /Catalyst/Numbers/Placeholders, and a warning
   * while any remain. Stable text on purpose: AlertManager clears by exact message, so the count
   * lives on its own key.
   */
  static void publishPlaceholders() {
    List<String> names = Constants.placeholders();
    CatalystLog.log("Numbers/Placeholders", names.toArray(new String[0]));
    CatalystLog.log("Numbers/PlaceholderCount", (long) names.size());
    String alert = "Constants still hold placeholder values - see /Catalyst/Numbers/Placeholders";
    if (names.isEmpty()) {
      AlertManager.getInstance().clearWarning("Numbers", alert);
    } else {
      AlertManager.getInstance().warning("Numbers", alert);
    }
  }

  /** The hopper CANrange, claimed in the CAN plan before it exists: Phoenix builds it, not Catalyst. */
  private static CANrange newHopperCanRange() {
    CANRegistry.register("HopperCANrange", Constants.Mechanisms.HOPPER_CANRANGE,
        Constants.SENSOR_BUS, "CANrange");
    return new CANrange(Constants.Mechanisms.HOPPER_CANRANGE,
        Constants.phoenixBus(Constants.SENSOR_BUS));
  }
}
