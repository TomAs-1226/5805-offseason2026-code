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
import frc.lib.catalyst.driver.ControlsManifest;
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
import frc.robot.aiming.ShotAim;
import frc.robot.autos.AutoRoutines;
import frc.robot.conveyor.Conveyor;
import frc.robot.deploy.Deploy;
import frc.robot.drive.Overdrive;
import frc.robot.feeder.Feeder;
import frc.robot.field.RebuiltFieldAnswers;
import frc.robot.hood.Hood;
import frc.robot.hub.HubActivity;
import frc.robot.intake.Intake;
import frc.robot.managers.HopperManager;
import frc.robot.managers.RobotManager;
import frc.robot.power.PowerManager;
import frc.robot.power.SupplyLimits;
import frc.robot.shooter.Shooter;
import frc.robot.shooter.ShooterConfig;
import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandNiDsXboxController;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.discrete.DigitalInput;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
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
 * health, the Pigeon and the Systemcore's own IMU as a pair, Physics Core with its constraints on the
 * driver's speed, three Limelights through VisionSubsystem, alerts, the auto chooser and its start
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
  /** Systemcore's own IMU, paired with the Pigeon for angular acceleration and a cross-check. */
  public final SystemCoreIMU onboard;
  public final DualIMU imu;
  /** Null unless Constants.Power.PDH_PRESENT. */
  public final PowerDistribution pdh;
  public final VisionSubsystem vision;
  // Sensors stay here so the managers depend on BooleanSuppliers, not devices. Both are in the
  // wiring plan (Constants): the CANrange on the mechanism bus with everything else it serves, the
  // tower sensor on a Systemcore SmartIO port - 581's DIO 9 does not exist on Systemcore.
  private final CANrange hopperCanRange;
  private final DigitalInput towerSensor;

  // ------------------------------------------------------------------ brains
  public final HubActivity hubActivity;
  public final HopperManager hopperManager;
  public final RobotManager robotManager;
  /** 581's power manager on Catalyst's motors: each mechanism's supply limit, by what the robot is doing. */
  public final PowerManager power;
  /** 581's shot model on Catalyst X1's V8 heading control: where Numbers aims while it scores or feeds. */
  public final NumbersAiming aiming;
  /** Overdrive, the driver's right bumper held: the drivetrain's full speed and 581's turbo currents. */
  final Overdrive overdrive;
  private volatile boolean overdriveHeld;
  public final NumbersAutos autos;
  public final AutoStartCheck startCheck;
  public final PhysicsCore physics;
  public final PhysicsConstraints constraints;
  /** The pre-drive system check (the System check mode; Console's pre-match card). */
  public final SystemCheck checks;
  /** Wheel zeroing, the module map and ratio checks, and coast-while-disabled. */
  final WheelSetup setup;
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
  final CommandNiDsXboxController driver = new CommandNiDsXboxController(Constants.Controllers.DRIVER);
  final CommandNiDsXboxController operator = new CommandNiDsXboxController(Constants.Controllers.OPERATOR);

  /**
   * Driver feel, through Catalyst's DriverProfile: the translation sticks' deadband, response curve
   * and speed cap, live from /Catalyst/Numbers/Driver/. LINEAR at 581's 0.07 drives exactly as 581's
   * advancedDrive deadband did, so a fresh robot drives like theirs. Rebuilt when a setting changes -
   * a DriverProfile is immutable.
   */
  private volatile DriverProfile profile =
      buildProfile(Constants.Driving.DEFAULT_CURVE, Constants.Driving.DEADBAND, Constants.Driving.MAX_SPEED);
  private final StringEntry curveEntry = NetworkTableInstance.getDefault()
      .getStringTopic(NumbersTunables.CURVE).getEntry(Constants.Driving.DEFAULT_CURVE.name());
  private final DoubleEntry stickDeadband = NetworkTableInstance.getDefault()
      .getDoubleTopic(NumbersTunables.DEADBAND).getEntry(Constants.Driving.DEADBAND);
  private final DoubleEntry speedCap = NetworkTableInstance.getDefault()
      .getDoubleTopic(NumbersTunables.SPEED_CAP).getEntry(Constants.Driving.MAX_SPEED);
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
  /** Both pads' rumble, through Catalyst's RumbleEvents and the live strength. */
  private final RumbleEvents rumble = new RumbleEvents(
      new ScaledRumble(Constants.Controllers.DRIVER, this::buzzStrength),
      new ScaledRumble(Constants.Controllers.OPERATOR, this::buzzStrength));

  // ------------------------------------------------------------------ state
  private boolean hasArmedHoming = false;
  /** Set by a bring-up mode: the managers skip their loop and every mechanism is left neutral. */
  private volatile boolean managersPaused = false;
  private int guardedPlaceholderCount = -1;
  private DriveGuard.Verdict driveVerdict;
  private DriveGuard.Verdict calibrateVerdict;

  Numbers() {
    curveEntry.set(Constants.Driving.DEFAULT_CURVE.name());
    stickDeadband.set(Constants.Driving.DEADBAND);
    speedCap.set(Constants.Driving.MAX_SPEED);
    rumbleStrength.set(1.0);
    rumbleOn.values().forEach(on -> on.set(true));
    aimKp.set(NumbersTunables.AIM_KP_DEFAULT);
    aimMaxRate.set(NumbersTunables.AIM_MAX_RATE_DEFAULT);
    aimExit.set(ShotAim.EXIT_BEHIND_M);
    aimTurns.set(true);

    // The spec sheet first, so everything built after it - the drivetrain, the cameras, every
    // Catalyst motor - adds itself to it (Console's Park view reads it).
    if (Constants.Power.PDH_PRESENT) {
      CANRegistry.register("PDH", Constants.Power.PDH_ID, "can_s" + Constants.Power.PDH_BUS_INDEX,
          "PowerDistributionHub");
    }
    pdh = Constants.Power.PDH_PRESENT
        ? new PowerDistribution(Constants.Power.PDH_BUS_INDEX, Constants.Power.PDH_ID,
            PowerDistribution.ModuleType.REV)
        : null;
    publishIdentity();

    // The drivetrain claims its CAN ids before Phoenix builds a single device, so a clash with the
    // plan is an exception naming both rather than two devices answering one id.
    drivetrain = NumbersDrivetrain.createDrivetrain();
    drive = NumbersDrivetrain.createSubsystem(drivetrain);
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
    hood = new Hood();
    shooter = new Shooter();
    deploy = new Deploy();
    // Phoenix builds the deploy's two Talons, so Catalyst's roster never hears of them; Console's
    // header strip counts motors from it.
    var deployMotors = deploy.getMechanism().getDifferentialMechanism();
    DeviceRoster.registerMotor("DeployLeader", Constants.MECHANISM_BUS, Constants.Mechanisms.DEPLOY_LEADER,
        deployMotors.getLeader()::isConnected);
    DeviceRoster.registerMotor("DeployFollower", Constants.MECHANISM_BUS, Constants.Mechanisms.DEPLOY_FOLLOWER,
        deployMotors.getFollower()::isConnected);
    hopperCanRange = newHopperCanRange();
    towerSensor = new DigitalInput(Constants.SmartIo.TOWER_SENSOR);
    hubActivity = new HubActivity();

    hopperManager =
        new HopperManager(
            deploy,
            intake,
            conveyor,
            feeder,
            () ->
                frc.robot.config.DSOptions.USE_CANRANGE.get()
                    && hopperCanRange.getDistance().getValueAsDouble() < HOPPER_FULL_DISTANCE_METERS,
            // 581's tower sensor reads FALSE when fuel is present (pull-up); de-polarised here so the
            // managers speak in "fuel present" terms, gated by the DS toggle.
            () -> frc.robot.config.DSOptions.USE_TOWER_SENSOR.get() && !towerSensor.get());
    robotManager = new RobotManager(hopperManager, hood, shooter, hubActivity);

    // The battery and the shot, as 581 has them for this robot (frc.robot.power, frc.robot.aiming):
    // RobotManager asks the power manager for a state on each transition, and asks the aim its
    // questions (on target in the feeder-to-shooter time? moving too fast? which field zone?).
    power = new PowerManager(powerChannels());
    robotManager.setPowerManager(power);
    aiming = new NumbersAiming(
        new ShotAim(new AimDriveShaper(
            new AimDriveShaper.Config().maxModuleSpeed(drive.getMaxSpeedMPS()), wheelPositions())),
        new AimedDrive());
    aiming.setField(new RebuiltFieldAnswers(Numbers::red));
    aiming.setTimeOfFlightTables(
        ShooterConfig.DISTANCE_TO_SCORE_TOF::get, ShooterConfig.DISTANCE_TO_FEED_TOF::get);
    robotManager.setAimingStatus(aiming);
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
        .dualIMU(imu)
        .accelerationSource(() -> pigeon.getAcceleration().orElse(new Translation2d()))
        .build();
    // Physics Core computes limits; applying them is this class's decision, in periodic(). The
    // chassis-only stability model ignores the deploy and the hood moving the centre of mass - a
    // follow-up can hand it an articulated model once those masses are known.
    constraints = PhysicsConstraints.builder()
        .physics(physics)
        .stability(StabilityModel.ofChassisOnly(model))
        .maxSpeedMps(drive.getMaxSpeedMPS())
        .build();

    vision = new VisionSubsystem(visionConfig());

    autos = new NumbersAutos(drive,
        new AutoRoutines.AutoContext(drive, robotManager, power, Numbers::red, this::aimedShot));
    startCheck = autos.startCheck(drive::getPose).tolerances(0.30, 10.0);
    checks = NumbersChecks.preDrive(this);
    HealthMonitor.systemCoreChecks();
    // Without a PDH the monitor still predicts from voltage alone; it just cannot see the load.
    brownout = BrownoutMonitor.builder()
        .totalCurrent(pdh != null ? pdh::getTotalCurrent : () -> 0.0)
        .build();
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
    // After the autos: the feeds mirror the auto chooser, which NumbersAutos made. "Auto Selector" is
    // the key AutoSelector's no-argument constructor publishes under.
    feeds = new ConsoleFeeds(drive, drivetrain, "Auto Selector");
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
    // record() is the loop period, and it is what publishes /Catalyst/Loop/Robot/ - begin() and end()
    // only time the work between them (Catalyst X1 brackets with those alone, and publishes nothing).
    loop.record();
    loop.begin();
    // With no op mode selected nothing runs the command scheduler - no Driver Station, or a pit
    // bench with none selected - so the mechanisms' and the drivetrain's periodics never tick and
    // the robot publishes nothing. Tick it here only then; the moment the Driver Station picks a
    // mode, that mode owns the scheduler, so nothing is ever ticked twice in a loop. The same goes
    // for Systemcore's own status, which the op mode publishes once a loop.
    if (RobotState.getOpModeId() == 0) {
      Scheduler.getDefault().run();
      SystemCoreStatus.getInstance().publish();
    }

    // The imperative main loop, 581-style: managers read sensors and set mechanism outputs every
    // tick, whether or not the robot is enabled (disabled, the outputs are neutral anyway).
    if (!managersPaused) {
      hubActivity.periodic();
      deploy.periodic();
      // The aim first: RobotManager's shot gates ask it, and read their tables at its distances.
      updateAim();
      // RobotManager before the hopper, as its contract says: it issues the hopper's score, feed and
      // idle requests in its loop, and the hopper acts on them the same loop, not the next.
      robotManager.periodic();
      hopperManager.periodic();
    }
    CatalystLog.log("Numbers/ManagersPaused", managersPaused);

    physics.update();
    brownout.update();
    // Overdrive: held, in teleop, not while shooting, and out on a brownout warning (see Overdrive).
    boolean overdriving = overdrive.update(overdriveHeld, RobotState.isTeleop() && RobotState.isEnabled(),
        aiming.shotAim().active(), brownout.atRisk());
    power.setTurbo(overdriving);
    power.periodic();
    // The one place the drivetrain's speed multiplier is written: Physics Core's scale (slip,
    // localisation confidence, tipping), times the driver's cap - 581's normal 4.75 m/s, or the whole
    // top speed in overdrive. Only ever below 1, and explained beside it.
    double scale = constraints.speedScale();
    double capScale = Math.min(1.0, overdrive.speedCapMps() / drive.getMaxSpeedMPS());
    drive.setSpeedMultiplier(scale * capScale);
    // Console's speed readout: overdrive's stripes and the TOP badge.
    CatalystLog.log("Drive/Overdrive", overdriving);
    CatalystLog.log("Drive/SpeedCapMps", drive.getMaxSpeedMPS() * scale * capScale);
    applyDriverFeel();
    // Stepped after the scheduler has run, as RumbleEvents asks.
    rumble.update();
    // CatalystOpMode ticks this too while a mode is selected; the monitor rate-limits itself.
    HealthMonitor.getInstance().update();
    if (!RobotState.isEnabled()) {
      startCheck.update();
    }
    setup.periodic();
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
    loop.end();
  }

  // ---------------------------------------------------------------- match phases

  /** The Drive op mode has started: 581's teleop hooks, then the sticks - or a refusal. */
  void startTeleop() {
    armHomingOnFirstEnable();
    hubActivity.teleopInit();
    robotManager.teleopInit();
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
    drive.setDefaultCommand(drive.idle());
    // The bindings go with the mode; a button still held as it ended must not stay pressed.
    overdriveHeld = false;
    power.setPrioritizeIntake(false);
  }

  /**
   * An autonomous op mode has started: 581's auto hooks, then the routine - unless it drives and the
   * drivetrain may not, when it is a refusal that says why and moves nothing.
   *
   * @param drives false only for a routine that never commands the drivetrain, which the guard
   *     then has no reason to refuse
   */
  Command autonomous(String name, boolean drives, Supplier<? extends Command> routine) {
    armHomingOnFirstEnable();
    hubActivity.autonomousInit();
    return drives ? guarded(name, DriveGuard.Use.DRIVE, routine) : routine.get();
  }

  /** Arms the hood and deploy homing sequences the first time the robot is enabled for a match. */
  private void armHomingOnFirstEnable() {
    if (!hasArmedHoming) {
      hasArmedHoming = true;
      armHoming();
    }
  }

  /**
   * Arms both homing sequences. Both mechanisms refuse position requests until homed (no absolute
   * encoders - they find zero on a hard stop by current spike), so this must happen before anything
   * asks them to move.
   */
  public void armHoming() {
    robotManager.homeShooterHoodRequest();
    hopperManager.homeDeployRequest();
  }

  // ---------------------------------------------------------------- driving

  /**
   * 581's teleop drive: field-centric, left stick translates, right stick turns, through
   * advancedDrive - the only Catalyst drive command honouring slew, snap and the speed multiplier.
   * The translation sticks go through the DriverProfile, which owns their deadband, so advancedDrive
   * applies none of its own; the turn stick keeps the same deadband, linear, as 581's did.
   */
  CatalystCommand teleopDrive() {
    return drive.advancedDrive(
        () -> profile.apply(-driver.getLeftY()),
        () -> profile.apply(-driver.getLeftX()),
        () -> MathUtil.applyDeadband(-driver.getRightX(), profile.deadband()),
        0.0);
  }

  /**
   * While RobotManager scores or feeds (WARMUP, PREPARE and the shot itself), the aim has the heading
   * and the driver keeps the translation, as 581's swerve does: V8 on Phoenix's facing request, the
   * driver's speed held to the shot's cap. A loop the aim has nothing usable for, the sticks drive as
   * they always do, so the driver is never left without the robot.
   */
  CatalystCommand aimedTeleopDrive() {
    return drive.run(() -> {
          if (!aiming.drive(drivetrain)) {
            double speed = drive.getMaxSpeedMPS() * drive.getSpeedMultiplier();
            drive.driveFieldCentric(
                profile.apply(-driver.getLeftY()) * speed,
                profile.apply(-driver.getLeftX()) * speed,
                MathUtil.applyDeadband(-driver.getRightX(), profile.deadband())
                    * drive.getMaxAngularRate() * drive.getSpeedMultiplier());
          }
        })
        .withName("Aimed drive");
  }

  /**
   * An auto shot: the robot held where it is while the aim turns it onto the hub, for 581's SHOOT
   * window - {@code minSeconds}, then until the hopper has stopped shooting, {@code maxSeconds} at
   * most. HopperManager.isShooting is true outside a shooting state, so a shot RobotManager has not
   * yet started waits the full window.
   */
  CatalystCommand aimedShot(double minSeconds, double maxSeconds) {
    double[] start = new double[1];
    return drive.run(() -> {
          if (!aiming.drive(drivetrain)) {
            drive.driveRobotCentric(0.0, 0.0, 0.0);
          }
        })
        .beforeStarting(() -> start[0] = Timer.getTimestamp())
        .untilTrue(() -> {
          double t = Timer.getTimestamp() - start[0];
          return t >= maxSeconds || (t >= minSeconds && !hopperManager.isShooting());
        })
        .withName("Aimed shot");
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
            NumbersTunables.AIM_MAX_RATE_DEFAULT));
    shot.setExitBehindM(NumbersTunables.knob(aimExit.get(ShotAim.EXIT_BEHIND_M), 0.0, 0.5, ShotAim.EXIT_BEHIND_M));

    Pose2d pose = drive.getPose();
    double[] asked = driverFieldVelocity();
    aiming.update(Timer.getTimestamp(), robotManager.getState(), red(), pose.getX(), pose.getY(),
        pose.getRotation().getRadians(), Math.toRadians(pigeon.getYawRate()), asked[0], asked[1],
        drive.getCurrentSpeed());
    double scoring = aiming.scoringDistanceM();
    if (Double.isFinite(scoring)) {
      robotManager.setScoringDistanceMeters(scoring);
    }
    double feeding = aiming.feedingDistanceM();
    if (Double.isFinite(feeding)) {
      robotManager.setFeedingDistanceMeters(feeding);
    }
  }

  /** What the driver's translation stick asks, on the field in the Blue Alliance's frame, m/s; nothing outside teleop. */
  private double[] driverFieldVelocity() {
    if (!RobotState.isTeleop() || !RobotState.isEnabled()) {
      return new double[] {0.0, 0.0};
    }
    double speed = drive.getMaxSpeedMPS() * drive.getSpeedMultiplier();
    return AimedDrive.toField(
        profile.apply(-driver.getLeftY()) * speed, profile.apply(-driver.getLeftX()) * speed, red());
  }

  /** The overdrive button: the driver's right bumper, and the simulation tests. */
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
    m.put(PowerManager.Load.INTAKE, SupplyLimits.of(intake.getMechanism().getMotor()));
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
    // Every binding below is also declared to ControlsManifest, which publishes
    // /Catalyst/Controls/.manifest for the tablet's controls screen. That screen is empty on a stock
    // Catalyst robot, and the question it answers - "which button does the thing I need" - gets asked
    // in a pit by whoever is standing there when the usual driver is not, thirty seconds before a
    // match. The answer was only ever in this file.
    //
    // Declared by hand, one line per binding, because the useful field is the description and no
    // wrapper can infer it: a generated manifest reading "A -> forceShootRequest" would look complete
    // while telling a pit nothing it could not guess.
    ControlsManifest.clear();

    driver.start().onTrue(drive.resetHeading());
    ControlsManifest.bind("Start", "Reset heading", "driver");
    if (driving) {
      // Catalyst 2.x's xBrake() holds for as long as it runs; 1.x's ended after one loop, which is
      // why this was drive.run(drive::setBrake) before.
      driver.x().whileTrue(drive.xBrake());
      ControlsManifest.bind("X (hold)", "X-brake", "driver");
      // While RobotManager scores or feeds, the aim turns the robot. Aim/Turns off gives the turn back
      // to the driver; the shot still waits for the heading.
      new Trigger(() -> aiming.shotAim().active() && aimTurns.get(true)).whileTrue(aimedTeleopDrive());
      // Overdrive, held (see Overdrive): Console shows it the way the Model S Plaid does.
      driver.rightBumper()
          .onTrue(runOnceIgnoringDisable(() -> holdOverdrive(true)))
          .onFalse(runOnceIgnoringDisable(() -> holdOverdrive(false)));
      ControlsManifest.bind("Right bumper (hold)", "Overdrive", "driver");
      // Held: releasing hands the robot straight back to the driver.
      driver.y().whileTrue(rangeAlign());
      ControlsManifest.bind("Y (hold)", "Auto-align to shot range", "driver");
    }
    // 581's operator left bumper: the intake gets the current while held (PRIORITIZE_INTAKE).
    operator.leftBumper()
        .onTrue(runOnceIgnoringDisable(() -> power.setPrioritizeIntake(true)))
        .onFalse(runOnceIgnoringDisable(() -> power.setPrioritizeIntake(false)));
    ControlsManifest.bind("Left bumper (hold)", "Give the intake the current", "operator");

    driver
        .rightTrigger(0.3)
        .onTrue(runOnceIgnoringDisable(() -> hopperManager.setDriverWantsIntake(true)))
        .onFalse(runOnceIgnoringDisable(() -> hopperManager.setDriverWantsIntake(false)));
    ControlsManifest.bind("Right trigger (hold)", "Intake", "driver");
    driver
        .leftBumper()
        .onTrue(runOnceIgnoringDisable(() -> hopperManager.setDriverWantsEject(true)))
        .onFalse(runOnceIgnoringDisable(() -> hopperManager.setDriverWantsEject(false)));
    ControlsManifest.bind("Left bumper (hold)", "Eject", "driver");

    driver.leftTrigger(0.3).onTrue(runOnceIgnoringDisable(robotManager::prepareScoreRequest));
    ControlsManifest.bind("Left trigger", "Prepare a shot (spin up and aim)", "driver");
    driver.a().onTrue(runOnceIgnoringDisable(robotManager::forceShootRequest));
    ControlsManifest.bind("A", "Shoot now, ready or not", "driver");
    driver.b().onTrue(runOnceIgnoringDisable(robotManager::idleRequest));
    ControlsManifest.bind("B", "Stop and idle", "driver");

    operator.y().onTrue(runOnceIgnoringDisable(robotManager::unjamRequest));
    ControlsManifest.bind("Y", "Unjam", "operator");
    operator.x().onTrue(runOnceIgnoringDisable(this::armHoming));
    ControlsManifest.bind("X", "Arm homing (hood and deploy re-home)", "operator");

    // Things worth feeling. Each has its own switch under /Catalyst/Numbers/Rumble/.
    buzzOn(new Trigger(() -> robotManager.getState() == frc.robot.managers.RobotManagerState.SCORE),
        Rumble.SHOOTING, RumbleEvents.Pattern.DOUBLE_TAP, RumbleEvents.Channel.DRIVER);
    buzzOn(new Trigger(hopperManager::isFull), Rumble.HOPPER_FULL, RumbleEvents.Pattern.SHORT,
        RumbleEvents.Channel.OPERATOR);
    buzzOn(new Trigger(brownout::atRisk), Rumble.BROWNOUT, RumbleEvents.Pattern.LONG, RumbleEvents.Channel.BOTH);
    buzzOn(constraints.tipRiskHigh(), Rumble.TIP_RISK, RumbleEvents.Pattern.LONG, RumbleEvents.Channel.DRIVER);
    buzzOn(RobotSafety.trippedTrigger(), Rumble.SAFETY_TRIP, RumbleEvents.Pattern.LONG, RumbleEvents.Channel.BOTH);
    if (!driving) {
      buzz(Rumble.DRIVE_REFUSED, RumbleEvents.Pattern.LONG, RumbleEvents.Channel.DRIVER);
    }
  }

  private static Command runOnceIgnoringDisable(Runnable action) {
    return Commands.runOnce(action).ignoringDisable(true);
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

  /** Home the hood alone: into its retracted stop by current spike, as every first enable does. */
  CatalystCommand homeHood() {
    return homing("Home hood", robotManager::homeShooterHoodRequest, hood::hasHomed,
        "the hood homed on its retracted stop (11 deg)",
        "the hood did not home in 5 s: check it moved DOWN toward its stop at -1 V, and the 10 A threshold");
  }

  /** Home the deploy alone: both motors together, into a stop by current spike (581's outer stop). */
  CatalystCommand homeDeploy() {
    return homing("Home deploy", hopperManager::homeDeployRequest, deploy::hasHomed,
        "the deploy homed on its outer stop (11.9 in), both sides together",
        "the deploy did not home in 5 s: check both sides moved OUT together, and the 35 A threshold");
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
      config.addLimelight(camera.name(), camera.mount());
    }
    return config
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
          public void addVisionMeasurement(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs) {
            drive.addVisionMeasurement(pose, timestamp,
                VecBuilder.fill(stdDevs.get(0, 0), stdDevs.get(1, 0), NO_VISION_HEADING));
            physics.observe(PoseObservation.of(pose, timestamp, "vision"));
          }

          // Seeding and re-anchoring replace the pose outright - heading included only while
          // disabled. A heading that jumped under a driving robot would swing field-centric forward
          // under the driver's thumbs; the driver's Start button still resets it.
          @Override
          public void resetPose(Pose2d pose, double timestamp) {
            Pose2d next = RobotState.isEnabled()
                ? new Pose2d(pose.getTranslation(), drive.getPose().getRotation())
                : pose;
            drive.resetPose(next);
            physics.observe(PoseObservation.of(next, timestamp, "vision-seed"));
          }
        })
        .fieldDimensions(Constants.FIELD_LENGTH_M, Constants.FIELD_WIDTH_M)
        .maxAcceptableDistance(2.0)
        // 581 drops tag fixes while turning faster than 100 deg/s. Catalyst takes rad/s.
        .rejectDuringSpin(Math.toRadians(100.0))
        .cameraHotCelsius(Constants.Vision.CAMERA_HOT_CELSIUS)
        .build();
  }

  /**
   * The System check mode: every device answering, battery up, cameras publishing, no drivetrain
   * placeholder left, then a second of driving forward with every wheel confirmed moving. It holds the
   * drivetrain for its whole length, so the drivetrain's idle default cannot interleave with the
   * drive step. Results under /Catalyst/SystemCheck/, where Console's pre-match card reads them.
   */
  CatalystCommand systemCheck() {
    return Commands.race(checks.run(), drive.run(() -> { }).withName("System check holds the drivetrain"))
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
  /**
   * Auto-align: drive to a distance the shot table was actually measured over, facing the hub.
   *
   * <p>The translation half of aiming. {@link frc.robot.aiming.ShotAim} keeps the robot pointed at the
   * goal while the driver moves and does that well; what it cannot do is fix where the driver is
   * standing, and a shot from outside the table's range is taken with the table's clamped end values.
   * See {@link frc.robot.aiming.ShotRangeAlign} for why the move is radial.
   *
   * <p>Held, not latched. Release and the driver has the robot back immediately — an alignment that
   * keeps driving after the button is let go is the kind of surprise that ends with a robot in a wall.
   *
   * <p>It re-reads the target every loop rather than capturing one at the start, so a pose correction
   * from vision mid-move updates where it is going instead of driving confidently to a stale point.
   *
   * <p>Refuses, and hands the driver back, whenever {@code rangeAlignTarget()} has nothing trustworthy
   * to say: no pose, on top of the hub, already in range, or no in-field distance on this bearing.
   */
  CatalystCommand rangeAlign() {
    return drive.driveToPose(
            () -> {
              double[] t = aiming.rangeAlignTarget();
              double[] hub = aiming.hub();
              if (t == null) {
                // Its own pose: driveToPose with where we already are is a no-op that finishes, which
                // is how "nothing to do" is expressed without a second control path.
                return drive.getPose();
              }
              // Face the hub from the target. The heading matters because the shot is taken from here:
              // arriving square to the hub means the shot needs no further turn.
              return new Pose2d(t[0], t[1],
                  new Rotation2d(Math.atan2(hub[1] - t[1], hub[0] - t[0])));
            },
            ALIGN_TRANSLATION_KP,
            ALIGN_TOLERANCE_M)
        .withName("Range align");
  }

  /** The align's follower gain. The autos' value, so an align drives the way an auto does. */
  private static final double ALIGN_TRANSLATION_KP = 5.0;

  /**
   * How close the align has to get, metres.
   *
   * Looser than the autos' 5 cm on purpose: the shot table is sampled every 1.4 m or so, and the
   * interpolation between samples is far flatter than 10 cm of standoff. Chasing a tighter tolerance
   * costs time on the field and buys nothing the shot can tell.
   */
  private static final double ALIGN_TOLERANCE_M = 0.10;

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
        Constants.MECHANISM_BUS, "CANrange");
    return new CANrange(Constants.Mechanisms.HOPPER_CANRANGE,
        Constants.phoenixBus(Constants.MECHANISM_BUS));
  }
}
