package frc.robot;

import com.ctre.phoenix6.CANBus;
import frc.lib.catalyst.hardware.CatalystCANBus;
import frc.lib.catalyst.util.DriverProfile;
import frc.robot.Placeholders.Kind;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.util.List;
import java.util.Properties;
import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

/**
 * Every CAN id, bus, SmartIO port and controller port on Numbers, and everything else about it that
 * only a tape measure, a scale or the wiring can know.
 *
 * <h2>The CAN plan</h2>
 *
 * <p><b>The ids are the robot's own</b>, read from the devices on 2026-10-06 (the first hardware
 * day), where the team had named each one in Tuner X. Those names and ids are the source of truth:
 * a device is never renumbered to suit this file. {@link Drivetrain} and {@link Mechanisms} list
 * them; an id still inside a {@code placeholder(...)} belongs to a device that did not answer that
 * day (the intake rollers, the hood, the hopper CANrange) and is still the plan.
 *
 * <p><b>One reading is not settled.</b> The backpack carries "Top/Bottom Floor" (26, 25) and
 * "Top/Bottom Transport" (24, 27). This file takes Floor as the conveyor and Transport as the
 * feeder. The team's motor tracking sheet used the same two words the other way about - transport
 * for the conveyor, floor for the intake rollers - so ask a person which rollers each pair turns
 * before trusting either.
 *
 * <p><b>Five buses, one constant each</b>, so moving any of them is a one-line change. There is no
 * CANivore on Numbers, so all five are Systemcore's own:
 *
 * <ul>
 *   <li>{@link #DRIVETRAIN_BUS}: {@code can_s2}. Phoenix swerve needs every module and the Pigeon on
 *       one bus, and this is the bus worth spending on them - see the controller note below.
 *   <li>{@link #SHOOTER_BUS}: {@code can_s0}. Shooter, hood and feeder: the shot, together.
 *   <li>{@link #SENSOR_BUS}: {@code can_s1}. The hopper CANrange, and the power board.
 *   <li>{@link #INTAKE_BUS}: {@code can_s4}. Intake rollers, separate from the extension gearboxes.
 *   <li>{@link #EXTENDER_BUS}: {@code can_s3}. The deploy - the intake extender - on its own.
 * </ul>
 *
 * <p><b>The five buses are three controllers.</b> {@code can_s0}+{@code can_s1} share an SPI host
 * and {@code can_s3}+{@code can_s4} share another; {@code can_s2} is alone, which is why the
 * drivetrain has it. Two buses at 55% each can overload the host they share while each looks fine
 * on its own, so the heaviest group is paired with the lightest: the shot with the CANrange, the
 * intake with the extender.
 *
 * <p><b>No CANivore means no CAN FD</b>, and Phoenix's swerve builder takes the odometry frequency
 * from the bus: 250 Hz on FD, 100 Hz on CAN 2.0, with no error either way. Ask the robot which it
 * got - {@code CatalystCANBus.of(DRIVETRAIN_BUS).isFD()} - rather than assuming. Bandwidth is not
 * the worry: the whole drivetrain is about a third of a 1 Mbit bus.
 *
 * <p>Any of them can be any bus {@code CatalystCANBus.of} understands: {@code "can_s0"} to {@code
 * "can_s4"}, or a CANivore's name, if one ever appears.
 *
 * <h2>Placeholders</h2>
 *
 * <p>Every guess is marked, and {@link #placeholders()} lists what is left; the robot publishes the
 * list under {@code /Catalyst/Numbers/Placeholders} and alerts while it is not empty. What a
 * placeholder holds back depends on its kind - see {@link Placeholders.Kind} and {@link
 * DriveGuard}: the robot refuses to drive while any drivetrain id, wheel zero, ratio or wheel
 * radius is still one.
 */
public final class Constants {
  private Constants() {}

  /**
   * The robot's placeholder registry. Declared before every field that marks one, and it has to be:
   * static fields initialise in declaration order, and marking into a registry that does not exist
   * yet is a NullPointerException in the class initialiser - the robot program crash-loops before
   * it has printed a line. (Found on Catalyst X1 by deploying.)
   */
  static final Placeholders PLACEHOLDERS = new Placeholders();

  /**
   * Bump this whenever the hardware changes in a way that invalidates a measurement taken on the
   * robot: modules moved between corners, a module rebuilt, an encoder swapped. Everything in the
   * stored file was recorded against a revision, and a file from another one is discarded rather
   * than reused. Offsets are keyed by corner but belong to the module: move a module and its offset
   * goes with it while the file still says where it used to be, and nothing errors.
   */
  public static final int SETUP_REVISION = 1;

  private static final String REVISION_KEY = "SETUP_REVISION";

  /**
   * Measurements made on the robot by the setup modes, so they outlive a reboot: a plain properties
   * file beside the jar, read once when this class loads. Not WPILib Preferences - those live in
   * NetworkTables, whose persistent file loads on the server thread after this class has already
   * asked (X1 counted boots to find that out). Same declaration-order rule as the registry.
   */
  private static final Properties STORED = loadStored();

  // ------------------------------------------------------------------ the robot itself
  public static final String ROBOT_NAME = "Numbers";
  public static final String CODE_VERSION = "0.3.0";
  public static final int TEAM = 5805;
  /** What the Systemcore answers on, for the laptop tools; team 5805's 10.TE.AM.2. */
  public static final String ROBOT_ADDRESS = "10.58.5.2";

  // ------------------------------------------------------------------ CAN buses
  /**
   * The drivetrain and the Pigeon. {@code can_s2} is the one Systemcore bus with an SPI controller
   * to itself, so it is the one worth giving to the twelve devices that must share a bus anyway.
   *
   * <p>This was a CANivore's name. Numbers has no CANivore; see the class comment for what that
   * costs (odometry rate, not bandwidth).
   */
  public static final String DRIVETRAIN_BUS = "can_s2";

  /**
   * The backpack: the four flywheel motors, the floor (the conveyor), the transport (the feeder), and
   * the hood when it has a motor. Read from the robot 2026-10-06: eight Talons answer on it.
   */
  public static final String SHOOTER_BUS = "can_s0";

  /** The hopper CANrange and the power board: a bus that barely talks. */
  public static final String SENSOR_BUS = "can_s1";

  /**
   * The intake rollers, on can_s4 separately from the extension gearboxes, as confirmed by Thomas
   * on 2026-10-09. Both roller device ids were confirmed by live discovery that day.
   */
  public static final String INTAKE_BUS = "can_s4";

  /** The deploy: the two intake gearbox motors. Read from the robot 2026-10-06, on can_s3. */
  public static final String EXTENDER_BUS = "can_s3";

  /** Every bus on the robot, for the Find motor mode and anything that sweeps them all. */
  public static java.util.List<String> allBuses() {
    return java.util.stream.Stream.of(DRIVETRAIN_BUS, SHOOTER_BUS, SENSOR_BUS, INTAKE_BUS, EXTENDER_BUS)
        .distinct().toList();
  }

  /** The Phoenix handle for a bus spec, for the Phoenix APIs that take a bus name. */
  public static CANBus phoenixBus(String spec) {
    return CatalystCANBus.of(spec).phoenix();
  }

  /**
   * On {@link #DRIVETRAIN_BUS}. Read from the robot on 2026-10-06 (Phoenix diagnostics, all thirteen on
   * {@code can_s2}); the names the team gave each device in Tuner X say which corner it is on, and those
   * names and ids are the source of truth. Do not renumber the devices to suit the code.
   */
  public static final class Drivetrain {
    private Drivetrain() {}

    public static final int PIGEON = 23;

    public static final int FL_DRIVE = 12;
    public static final int FL_STEER = 11;
    public static final int FL_ENCODER = 19;
    public static final int FR_DRIVE = 15;
    public static final int FR_STEER = 14;
    public static final int FR_ENCODER = 16;
    public static final int BL_DRIVE = 21;
    public static final int BL_STEER = 20;
    public static final int BL_ENCODER = 22;
    public static final int BR_DRIVE = 18;
    public static final int BR_STEER = 17;
    public static final int BR_ENCODER = 13;
  }

  /**
   * The ids without a placeholder(...) were read from the robot on 2026-10-06, and the names the team
   * gave them in Tuner X say what each is: "Top/Bottom Floor" is the conveyor (26, 25), "Top/Bottom
   * Transport" the feeder (24, 27), "Flywheel left/right upper/lower" the shooter (30-33), and the two
   * "Intake Gearbox" motors the deploy (38, 39). The intake rollers, the hood and the hopper CANrange
   * did not answer and are still the plan.
   */
  public static final class Mechanisms {
    private Mechanisms() {}

    /** Deploy is a CTRE DifferentialMechanism: the leader leads, the follower is mounted opposed. */
    public static final int DEPLOY_LEADER = 38;
    public static final int DEPLOY_FOLLOWER = 39;

    /** Left intake roller, confirmed by Thomas and discovered on can_s4 on 2026-10-09. */
    public static final int INTAKE_LEFT = 50;
    /** Right intake roller, confirmed by Thomas and discovered on can_s4 on 2026-10-09. */
    public static final int INTAKE_RIGHT = 31;

    public static final int CONVEYOR_TOP = 26;
    public static final int CONVEYOR_BOTTOM = 25;

    public static final int FEEDER_TOP = 24;
    public static final int FEEDER_BOTTOM = 27;

    /** "Hood_Motor" on {@link Constants#SENSOR_BUS}, read from the robot 2026-10-07. */
    public static final int HOOD = 29;

    /**
     * The intake deploy's travel from one end to the other, in motor rotations (two rack teeth each),
     * measured by hand with the motors off (TravelSetup, Setup/MeasureTravel). Until it has been, the
     * deploy refuses to move: its limits are laid over this number.
     */
    public static final double DEPLOY_TRAVEL_MOTOR_ROTATIONS = stored(Kind.OTHER,
        "Mechanisms.DEPLOY_TRAVEL_MOTOR_ROTATIONS", frc.robot.deploy.Deploy.NOMINAL_TRAVEL_MOTOR_ROTATIONS);

    /**
     * The hood's travel above its bottom stop, degrees, measured the same way. Until it has been the
     * hood runs 581's range, which is the range it was built to.
     */
    public static final double HOOD_TRAVEL_DEG = stored(Kind.OTHER,
        "Mechanisms.HOOD_TRAVEL_DEG", frc.robot.hood.Hood.NOMINAL_TRAVEL_DEG);

    // Shooter: four motors, but only TOP_RIGHT is ever commanded - the other three are Phoenix
    // Followers of it. 581's source comments claim top-left leads; it does not.
    public static final int SHOOTER_BOTTOM_LEFT = 31;
    public static final int SHOOTER_BOTTOM_RIGHT = 32;
    public static final int SHOOTER_TOP_LEFT = 30;
    public static final int SHOOTER_TOP_RIGHT = 33;

    /**
     * The hopper's fill sensor - what replaces 581's beam-break. 581 put theirs on the rio bus
     * (comp) or the CANivore (practice); this one is on {@link Constants#SENSOR_BUS}.
     *
     * <p>Not on the tracking sheet - that sheet tracks motors - so this id is ours to pick, and
     * it is picked clear of every motor number on the robot. 27 would have been legal (it is on
     * another bus, and each bus is its own id space) but 27 is also "Num Floor" on the sheet,
     * and two things called 27 on one robot is a person's mistake waiting to happen at a bench.
     */
    public static final int HOPPER_CANRANGE = 42; // "CANrange" on can_s1, read from the robot 2026-10-07
  }

  /**
   * The power distribution hub. Off until one is on the bus: a {@code PowerDistribution} for a
   * device that is not there reports a CAN error every time it is read. WPILib addresses it by
   * Systemcore bus index, so it cannot sit on a CANivore.
   */
  public static final class Power {
    private Power() {}

    public static final boolean PDH_PRESENT = placeholder("Power.PDH_PRESENT", false);
    public static final int PDH_BUS_INDEX = placeholder("Power.PDH_BUS_INDEX", 1);
    public static final int PDH_ID = placeholder("Power.PDH_ID", 1);
  }

  /** Driver Station USB ports. 581 drives with two pads. */
  public static final class Controllers {
    private Controllers() {}

    /** The one pad: Numbers has a single driver and no operator. */
    public static final int DRIVER = 0;
  }

  /**
   * One device in the CAN plan.
   *
   * @param name what the robot calls it, as CANRegistry and the Find motor mode report it
   * @param leader the device it follows, or "" for one that is commanded itself
   * @param positive what positive output should visibly do, for the Find motor mode's direction
   *     check; "" where one motor alone shows nothing useful (a drive motor: the Wheel directions
   *     mode checks those)
   */
  public record CanDevice(String name, String bus, int id, String type, String leader, String positive) {}

  /**
   * Every CAN device on the robot, as planned, for the plan's own checks and the Find motor mode.
   * The robot claims each of these in CANRegistry as it builds them, which is what turns a
   * duplicate into a boot-time exception; this list is what a test checks without a robot.
   */
  public static List<CanDevice> canPlan() {
    String d = DRIVETRAIN_BUS;
    String sh = SHOOTER_BUS, se = SENSOR_BUS, in = INTAKE_BUS, ex = EXTENDER_BUS;
    List<CanDevice> plan = new java.util.ArrayList<>();
    plan.add(new CanDevice("Pigeon", d, Drivetrain.PIGEON, "Pigeon2", "", ""));
    int[][] modules = {
      {Drivetrain.FL_DRIVE, Drivetrain.FL_STEER, Drivetrain.FL_ENCODER},
      {Drivetrain.FR_DRIVE, Drivetrain.FR_STEER, Drivetrain.FR_ENCODER},
      {Drivetrain.BL_DRIVE, Drivetrain.BL_STEER, Drivetrain.BL_ENCODER},
      {Drivetrain.BR_DRIVE, Drivetrain.BR_STEER, Drivetrain.BR_ENCODER},
    };
    String[] corners = {"FrontLeft", "FrontRight", "BackLeft", "BackRight"};
    for (int i = 0; i < 4; i++) {
      plan.add(new CanDevice(corners[i] + "Drive", d, modules[i][0], "TalonFX", "", ""));
      plan.add(new CanDevice(corners[i] + "Steer", d, modules[i][1], "TalonFX", "",
          "the " + corners[i] + " module turns"));
      plan.add(new CanDevice(corners[i] + "Encoder", d, modules[i][2], "CANcoder", "", ""));
    }
    plan.add(new CanDevice("DeployLeader", ex, Mechanisms.DEPLOY_LEADER, "TalonFX", "", "the deploy extends"));
    plan.add(new CanDevice("DeployFollower", ex, Mechanisms.DEPLOY_FOLLOWER, "TalonFX", "DeployLeader", ""));
    plan.add(new CanDevice("IntakeLeft", in, Mechanisms.INTAKE_LEFT, "TalonFX", "",
        frc.robot.intake.Intake.RIGHT_ONLY ? "damaged pulley; held neutral" : "the intake rollers pull fuel in"));
    plan.add(new CanDevice("IntakeRight", in, Mechanisms.INTAKE_RIGHT, "TalonFX",
        frc.robot.intake.Intake.RIGHT_ONLY ? "" : "IntakeLeft",
        frc.robot.intake.Intake.RIGHT_ONLY ? "the intake rollers pull fuel in" : ""));
    plan.add(new CanDevice("ConveyorTop", sh, Mechanisms.CONVEYOR_TOP, "TalonFX", "",
        "the conveyor carries fuel toward the feeder"));
    plan.add(new CanDevice("ConveyorBottom", sh, Mechanisms.CONVEYOR_BOTTOM, "TalonFX", "ConveyorTop", ""));
    plan.add(new CanDevice("FeederTop", sh, Mechanisms.FEEDER_TOP, "TalonFX", "",
        "the feeder pushes fuel up into the shooter"));
    plan.add(new CanDevice("FeederBottom", sh, Mechanisms.FEEDER_BOTTOM, "TalonFX", "FeederTop", ""));
    plan.add(new CanDevice("Hood", se, Mechanisms.HOOD, "TalonFX", "",
        "the hood's angle rises: its front end lifts, flattening the shot"));
    plan.add(new CanDevice("ShooterBottomLeft", sh, Mechanisms.SHOOTER_BOTTOM_LEFT, "TalonFX", "ShooterTopRight", ""));
    plan.add(new CanDevice("ShooterBottomRight", sh, Mechanisms.SHOOTER_BOTTOM_RIGHT, "TalonFX", "ShooterTopRight", ""));
    plan.add(new CanDevice("ShooterTopLeft", sh, Mechanisms.SHOOTER_TOP_LEFT, "TalonFX", "ShooterTopRight", ""));
    plan.add(new CanDevice("ShooterTopRight", sh, Mechanisms.SHOOTER_TOP_RIGHT, "TalonFX", "",
        "the flywheel spins the shooting way: its surface moves up past the fuel toward the exit"));
    plan.add(new CanDevice("HopperCANrange", se, Mechanisms.HOPPER_CANRANGE, "CANrange", "", ""));
    if (Power.PDH_PRESENT) {
      // On the sensor bus, not the drivetrain's: the power board talks steadily and the drivetrain's
      // bus is the one carrying odometry.
      plan.add(new CanDevice("PDH", "can_s" + Power.PDH_BUS_INDEX, Power.PDH_ID, "PowerDistributionHub", "", ""));
    }
    return List.copyOf(plan);
  }

  // ------------------------------------------------------------------ chassis
  /**
   * The chassis, as far as the drivetrain math and the spec sheet need it.
   *
   * <p>The geometry is <b>measured</b>, from Numbers' own Onshape CAD: the glTF export "Assembly
   * 1.gltf" of 2026-09-17, processed into {@code ~/dev/CatalystConsole/src/vendor/robot.json}
   * ({@code modules}, {@code framePerimeter}, {@code bounds}; confidence "high" for each). The four
   * steering axes sit at x = +-0.2794 m and y = +-0.2985 m - 11.0 and 11.75 in, 581's practice bot to
   * the millimetre. 581's comp bot file says half that (5.5 / 5.875 in), almost certainly a halving
   * mistake: do not copy it. {@link TunerConstants} reads the module positions from here, so the two
   * cannot disagree.
   */
  public static final class Chassis {
    private Chassis() {}

    /** Robot centre to each steering axis, front-to-back, inches (CAD: 0.2794 m). */
    public static final double MODULE_X_IN = 11.0;
    /** Robot centre to each steering axis, side-to-side, inches (CAD: 0.2985 m). */
    public static final double MODULE_Y_IN = 11.75;

    public static final double WHEELBASE_M = 2 * MODULE_X_IN * 0.0254;   // front-to-back
    public static final double TRACK_WIDTH_M = 2 * MODULE_Y_IN * 0.0254;  // side-to-side
    /** Centre to a wheel: what the wheel radius calibration turns about. */
    public static final double DRIVE_BASE_RADIUS_M = Math.hypot(WHEELBASE_M / 2, TRACK_WIDTH_M / 2);

    /** Frame perimeter without bumpers, inches: the frame tubes' outer box in CAD (0.6858 x 0.7239 m). */
    public static final double FRAME_LENGTH_IN = 27.0;
    public static final double FRAME_WIDTH_IN = 28.5;
    /** PLACEHOLDER: the CAD places the bumper mounts, not the bumpers. */
    public static final double BUMPER_THICKNESS_IN = placeholder("Chassis.BUMPER_THICKNESS_IN", 3.5);
    /** Overall height at rest, hood retracted: the top of the CAD's bounding box. */
    public static final double HEIGHT_M = 0.555;

    /** Measured 2026-10-08: 139.8 lb with battery and bumpers on the scale. */
    public static final double MASS_KG = 139.8 * 0.45359237;
    /** PLACEHOLDER: a shooter robot carries its weight higher than a bare drivebase. */
    public static final double CENTER_OF_MASS_HEIGHT_M = placeholder("Chassis.CENTER_OF_MASS_HEIGHT_M", 0.25);
    /** Uniform-box estimate: m/12 (l^2 + w^2). Refine from a swing test if it ever matters. */
    public static final double MOI_KG_M2 = MASS_KG / 12.0
        * (Math.pow(FRAME_LENGTH_IN * 0.0254, 2) + Math.pow(FRAME_WIDTH_IN * 0.0254, 2));
    /** Carpet against tread, for Physics Core's traction model. */
    public static final double WHEEL_FRICTION = 1.1;

    public static final String BATTERY = "MK ES17-12";
    public static final String DRIVE_MOTOR = "Kraken X60";
    public static final String STEER_MOTOR = "Kraken X44";

    /**
     * PLACEHOLDER: where the Pigeon and the Systemcore sit, metres from robot centre, X forward, Y
     * left - for the IMU pair, which compares their accelerations. The CAD export does not place the
     * electronics.
     */
    public static final Translation2d PIGEON_POSITION =
        placeholder("Chassis.PIGEON_POSITION", new Translation2d(0.0, 0.0));
    public static final Translation2d SYSTEMCORE_POSITION =
        placeholder("Chassis.SYSTEMCORE_POSITION", new Translation2d(0.0, 0.0));
    /** PLACEHOLDER: how the Systemcore is mounted, for its own IMU. */
    public static final OnboardIMU.MountOrientation SYSTEMCORE_MOUNT =
        placeholder("Chassis.SYSTEMCORE_MOUNT", OnboardIMU.MountOrientation.FLAT);
    /** PLACEHOLDER: the Pigeon's mount yaw, degrees; 581 mounted theirs at -90. */
    public static final double PIGEON_MOUNT_YAW_DEG = placeholder("Chassis.PIGEON_MOUNT_YAW_DEG", -90.0);
  }

  // ------------------------------------------------------------------ field
  /**
   * The REBUILT field: the field model's numbers, "field" in WPILib's 2026-rebuilt-welded AprilTag
   * layout, so every AllianceFlipUtil.configure in the robot agrees.
   */
  public static final double FIELD_LENGTH_M = frc.robot.field.RebuiltField.FIELD_LENGTH_X;
  public static final double FIELD_WIDTH_M = frc.robot.field.RebuiltField.FIELD_WIDTH_Y;

  // ------------------------------------------------------------------ vision
  /**
   * The three AprilTag Limelight 4s 581's comp bot runs, all MegaTag2, with 581's measured mounts
   * ({@code comp-bot/.../vision/CameraConfigs.java}). 581's fourth camera, the ground camera that
   * finds game pieces, is not here on purpose: it must never feed the pose.
   *
   * <p>Thomas confirms all three mounts match 581 (2026-10-22). They remain PLACEHOLDERs until
   * the shop known-pose and slow-spin checks validate each installed camera. A
   * wrong mount is a confidently wrong pose: compare
   * {@code /Catalyst/Vision/<camera>/RobotToCamera} with the robot and the cameras with each other.
   */
  public static final class Vision {
    private Vision() {}

    /**
     * One Limelight.
     *
     * @param name the NetworkTables name it publishes under, which the camera's own web page sets
     * @param address its static address on 10.58.5.x, for the laptop tools
     * @param mount robot centre on the floor to lens, NWU: metres X forward, Y left, Z up; then
     *     roll, pitch, yaw, right-handed - so a camera tilted UP has a NEGATIVE pitch
     */
    public record Camera(String name, String address, Transform3d mount) {
      public String role() { return name.equals("limelight-shooter") ? "rear" : name.replace("limelight-", ""); }
      public String streamUrl() { return "http://" + address + ":5800/"; }
    }

    // Thomas confirmed matching rear-camera geometry with 581 on 2026-10-08. Use this transform
    // as the initial configuration; the placeholder records that its pose has not been checked here.
    public static final Camera SHOOTER = placeholder("Vision.SHOOTER",
        new Camera("limelight-shooter", "10.58.5.13", from581(-12.6378, -0.0002, 16.156, 20.0, 180.0, 0.0)));
    // Side addresses are a unique planned assignment, not a discovery of connected hardware.
    public static final Camera LEFT = placeholder("Vision.LEFT",
        new Camera("limelight-left", "10.58.5.12", from581(-7.5115, -13.9087, 16.5995, 15.0, 90.0, 0.0)));
    public static final Camera RIGHT = placeholder("Vision.RIGHT",
        new Camera("limelight-right", "10.58.5.11", from581(-7.5111, 13.9087, 16.5995, 15.0, -90.0, 0.0)));

    /**
     * Every installed pose camera, in the order VisionSubsystem is given them. The three-camera
     * preparation candidate retains each camera's independent qualification and health checks.
     * A camera listed and absent is a standing error on the
     * Driver Station and a failed line in the system check.
     */
    public static final List<Camera> ALL = List.of(SHOOTER, LEFT, RIGHT);

    /** Camera CPU temperature at which vision health calls it hot. LL4s throttle above ~85 C. */
    public static final double CAMERA_HOT_CELSIUS = 80.0;

    /**
     * A tag fix's XY standard deviation is {@code BASE x (1 + d^2 x SCALING) / tags}, d the distance
     * to the tags in metres (Catalyst's VisionSubsystem). 581 uses {@code 0.01 x d^0.8}: at 1 / 2 /
     * 3 / 4 m that is 0.010 / 0.017 / 0.024 / 0.030 m. These give 0.058 / 0.080 / 0.118 / 0.170 m,
     * about five times less trust than 581, on purpose: our camera mounts are not yet measured as
     * well as theirs. Tighten toward 581 once the taped-spot and hand-push tests pass.
     */
    public static final double XY_STD_DEV_BASE = 0.05;

    public static final double XY_STD_DEV_DISTANCE_SCALING = 0.15;

    /**
     * 581's camera numbers to the NWU transform Catalyst's LimelightSource takes (and uploads as
     * {@code camerapose_robotspace_set}).
     *
     * <p>581 wrote them the 2026 Limelight way: forward, <b>right</b>, up in inches, then pitch
     * <b>up-positive</b>, yaw counter-clockwise-positive, roll - their left camera sits at right =
     * -13.9 in facing yaw +90, their shooter camera looks up at the hub at pitch +20. NWU puts Y to
     * the left and, being right-handed, makes a nose-up pitch negative. Limelight OS 2027 unified on
     * NWU (Catalyst's LimelightSource notes that a 2026 transform needs exactly these two signs
     * flipped), so the side and the pitch change sign here and nothing else does.
     */
    static Transform3d from581(
        double forwardIn, double rightIn, double upIn, double pitchUpDeg, double yawDeg, double rollDeg) {
      return new Transform3d(
          new Translation3d(forwardIn * 0.0254, -rightIn * 0.0254, upIn * 0.0254),
          new Rotation3d(
              Math.toRadians(rollDeg), Math.toRadians(-pitchUpDeg), Math.toRadians(yawDeg)));
    }
  }

  // ------------------------------------------------------------------ driving feel
  /** Driver feel, through Catalyst's DriverProfile; live under /Catalyst/Numbers/Driver/. */
  public static final class Driving {
    private Driving() {}

    /** Small centre-noise allowance for direct translation response; live under Driver/Deadband. */
    public static final double DEADBAND = 0.02;
    /** No cap: the driver gets the whole robot. */
    public static final double MAX_SPEED = 1.0;
    public static final DriverProfile.Curve DEFAULT_CURVE = DriverProfile.Curve.LINEAR;
    /**
     * Small independent turn deadband, live under Driver/TurnDeadband. A controller with more
     * centre drift can be adjusted there without changing the translation response.
     */
    public static final double TURN_DEADBAND = 0.02;
    /** A shared-control decision older than this is not this loop's, and is not sent, s. */
    public static final double STALE_DECISION_S = 0.1;
    /** The fastest the heading hold may turn the robot, rad/s: a hold corrects, it does not swing. */
    public static final double HOLD_MAX_RATE_RADPS = 2.5;
    /**
     * Physics Core may lower the launch limit to what the carpet and the robot's stability allow, but
     * never under this: its model stands on mass and centre-of-mass placeholders until they are
     * measured, and a wrong one must not make the robot crawl.
     */
    public static final double MIN_ACCEL_LIMIT_MPS2 = 4.0;
    /**
     * The same floor for braking, and higher: a wrong model may cost a gentle launch, never the
     * driver's stop. From 4 m/s this is half a second and a metre.
     */
    public static final double MIN_DECEL_LIMIT_MPS2 = 8.0;
    /**
     * How long one tap of the unjam button runs the unjam, s. Long enough to back a wedged ball out
     * and feed it again, short enough that a tap by accident costs little. Live under
     * Driver/UnjamTapSeconds.
     */
    public static final double UNJAM_TAP_S = 1.0;
    /** How far a trigger must be pulled to count as held, 0 to 1. Shoot and intake are on them. */
    public static final double TRIGGER_PRESSED = 0.3;
    /**
     * Intake and face: the heading gain and the fastest it may swing the robot, rad/s. Faster than the
     * hold (it follows a stick, it does not only correct). October 12: stronger tracking and a
     * bounded faster turn request; actual motion remains limited by the native modules and traction.
     * Live under Driver/FaceTravelKp and Driver/FaceTravelMaxRateRadps.
     */
    public static final double FACE_TRAVEL_KP = 7.5;
    public static final double FACE_TRAVEL_MAX_RATE_RADPS = 5.0;
    /** Explicit LB facing ramps in faster; passive hold/bump keep their original shared-control ramp. */
    public static final double FACE_TRAVEL_RAMP_SECONDS = 0.12;
    /** Rate damping for fast FACE braking; zero/invalid feedback never becomes a damping command. */
    public static final double FACE_TRAVEL_YAW_DAMPING = 0.20;
    /**
     * How far the left stick must be pushed, as a share of the speed cap, before its direction is
     * taken as where to face. Nearer the centre the direction is the deadband's edge and noise.
     */
    public static final double FACE_TRAVEL_MIN_STICK = 0.15;
    /**
     * Intake and face turns the robot about the intake, not about its centre: the point this far ahead
     * of the centre goes where the stick says and the rest of the robot swings round behind it
     * (frc.robot.drive.PivotTurn). By the CAD the frame's front edge is 0.343 m ahead and the intake
     * slides 0.30 m out of it; nothing has measured it on the robot. 0 turns about the centre again.
     * Live under Driver/FacePivotForwardM.
     */
    public static final double FACE_PIVOT_FORWARD_M = 0.64;
  }

  // ------------------------------------------------------------------ the registry

  /** A placeholder that holds nothing back: reported, counted, alerted on. */
  static <T> T placeholder(String name, T value) {
    return PLACEHOLDERS.mark(Kind.OTHER, name, value);
  }

  /** A drivetrain id or bus that is still the plan. Refuses all drivetrain motion. */
  static <T> T wiring(String name, T value) {
    return PLACEHOLDERS.mark(Kind.DRIVE_WIRING, name, value);
  }

  /** A swerve ratio or radius not yet measured. Refuses teleop and autonomous. */
  static <T> T calibration(String name, T value) {
    return PLACEHOLDERS.mark(Kind.DRIVE_CALIBRATION, name, value);
  }

  /**
   * A measurement a setup mode makes on the robot and keeps on disk. Until it has been made it is a
   * placeholder of {@code kind} holding {@code fallback}.
   */
  static double stored(Kind kind, String name, double fallback) {
    return isStored(name) ? storedOr(name, fallback) : PLACEHOLDERS.mark(kind, name, fallback);
  }

  /** Whether the constant called {@code name} still holds its placeholder value. */
  static boolean isPlaceholder(String name) {
    loadAll();
    return PLACEHOLDERS.contains(name);
  }

  /** Every placeholder still standing, with its kind, in declaration order. */
  public static List<Placeholders.Entry> placeholderEntries() {
    loadAll();
    return PLACEHOLDERS.all();
  }

  /** The names of every placeholder still standing, in declaration order. */
  public static List<String> placeholders() {
    loadAll();
    return PLACEHOLDERS.names();
  }

  /**
   * The measurement is made: {@code name} stops being a placeholder for the rest of this boot, and
   * is stored so the next boot starts from it. For a setup mode that has already written the value
   * to the device.
   */
  static void measured(String name, double value) {
    store(name, value);
    PLACEHOLDERS.resolve(name);
  }

  /**
   * Touch every class that marks placeholders, so a count asked for early is still complete: a
   * nested class's statics run on first use, not with this class's.
   */
  private static void loadAll() {
    Object[] touch = {
      Drivetrain.PIGEON, Mechanisms.HOOD, Power.PDH_ID, Chassis.MASS_KG,
      Vision.SHOOTER, TunerConstants.FrontLeft
    };
    if (touch.length == 0) {
      throw new AssertionError();
    }
  }

  // ------------------------------------------------------------------ stored measurements

  /** Whether a setup mode has measured this value on this robot. */
  static boolean isStored(String name) {
    synchronized (STORED) {
      return STORED.containsKey(name);
    }
  }

  /** The stored value, or the fallback - without counting a placeholder. */
  static double storedOr(String name, double fallback) {
    String text;
    synchronized (STORED) {
      text = STORED.getProperty(name);
    }
    if (text == null) {
      return fallback;
    }
    try {
      return Double.parseDouble(text.trim());
    } catch (NumberFormatException e) {
      return fallback;
    }
  }

  /** Record a measurement for the next boot. Written through at once. */
  static void store(String name, double value) {
    synchronized (STORED) {
      STORED.setProperty(name, Double.toString(value));
      // Beside it and then renamed over it, never written in place: this file is the only copy of the
      // wheel zeros and it is rewritten at every boot (BOOT_COUNT). Power lost half-way through a
      // write in place leaves it empty, and a robot with no wheel zeros refuses to drive.
      File target = storedFile();
      File next = new File(target.getPath() + ".new");
      try {
        try (FileOutputStream out = new FileOutputStream(next)) {
          STORED.store(out, "Numbers: measured on the robot by its setup modes. Delete a line to measure it again.");
          out.getFD().sync();
        }
        java.nio.file.Files.move(next.toPath(), target.toPath(),
            java.nio.file.StandardCopyOption.REPLACE_EXISTING, java.nio.file.StandardCopyOption.ATOMIC_MOVE);
      } catch (IOException e) {
        System.err.println("[Numbers] could not write " + target + ": " + e);
      }
    }
  }

  /** Every stored measurement, one {@code name=value} per line, for the dashboard. */
  static String storedSummary() {
    StringBuilder sb = new StringBuilder();
    synchronized (STORED) {
      STORED.stringPropertyNames().stream().sorted()
          .forEach(k -> sb.append(k).append('=').append(STORED.getProperty(k)).append('\n'));
    }
    return sb.toString();
  }

  /** In the program's working directory - /home/systemcore on the robot - beside its jar. */
  private static File storedFile() {
    return new File(System.getProperty("user.dir"), "numbers-setup.properties");
  }

  private static Properties loadStored() {
    Properties p = new Properties();
    File f = storedFile();
    if (f.exists()) {
      try (FileInputStream in = new FileInputStream(f)) {
        p.load(in);
      } catch (IOException | RuntimeException e) {
        // RuntimeException too: a garbled escape in the file throws IllegalArgumentException, and
        // from here that is the program failing to start, every time it is restarted.
        System.err.println("[Numbers] could not read " + f + ": " + e);
        p.clear();
      }
    }
    int found;
    try {
      found = Integer.parseInt(p.getProperty(REVISION_KEY, "-1").trim());
    } catch (NumberFormatException e) {
      found = -1;
    }
    if (!p.isEmpty() && found != SETUP_REVISION) {
      System.err.println("[Numbers] stored measurements are from setup revision " + found
          + ", this code is revision " + SETUP_REVISION + " - discarding " + p.size()
          + " value(s). Re-run the setup modes.");
      p.clear();
    }
    p.setProperty(REVISION_KEY, Integer.toString(SETUP_REVISION));
    return p;
  }
}
