package frc.robot;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveRequest;
import frc.lib.catalyst.logging.CatalystLog;
import frc.lib.catalyst.util.AlertManager;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;
import org.wpilib.networktables.BooleanEntry;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.system.Timer;

/**
 * Wheel setup without Tuner X, ported from Catalyst X1's: done with the robot disabled and someone's
 * hands on the modules, everything it learns under {@code /Catalyst/Numbers/Setup}.
 *
 * <ol>
 *   <li><b>Is the module map right, and what are the ratios?</b> Turn one module by hand a quarter
 *       turn and let go. That module's own motors turn with it - the steer rotor by the steer ratio,
 *       the drive rotor by the coupling ratio - and no other motor on the robot does. Once the modules
 *       have been still for most of a second this reads which rotors moved against the four
 *       CANcoders and compares that with the CAN plan: {@code Setup/ModuleCheck/<module>} says OK or
 *       MISMATCH. It also publishes what it measured, {@code Setup/Modules/<module>/SteerRatio} and
 *       {@code .../CouplingRatio}: WCP does not publish the X2c's coupling, so this is where
 *       {@code TunerConstants.COUPLING_RATIO} comes from. The coupling reading needs the wheel held
 *       still while its module turns - the carpet does that with the robot on the floor.
 *   <li><b>The drive ratio.</b> {@code Setup/Modules/<module>/DriveRotorTurns} counts the drive
 *       rotor from the last reset ({@code Setup/ResetDriveTurns}); roll one wheel exactly ten turns by
 *       hand with its module held straight and {@code .../DriveRatioIfTenTurns} is the drive ratio.
 *   <li><b>Where is straight ahead?</b> Point all four wheels forward, bevel gears all on the robot's
 *       left (what CTRE's generator assumes), then {@link #zeroWheels}: it reads each CANcoder, writes
 *       the magnet offset that makes the reading zero into the encoder, and stores it on the robot so
 *       every boot after applies it too - and the offset stops being a placeholder. Triggered by the
 *       "Zero wheels here" utility mode, or from any NetworkTables client by setting
 *       {@code Setup/ZeroWheels} true while disabled - the laptop reading the encoders can do it.
 * </ol>
 *
 * <p>Manual wheel setup needs the modules to turn by hand: an explicitly selected calibration hold
 * coasts the drivetrain. Ordinary disabled and enabled operation both brake it.
 *
 * <p>What X1's needed and Numbers' does not: discovering motors on unknown ids through the Phoenix
 * diagnostic server. Numbers has a CAN plan, and the Find motor mode checks it id by id.
 */
final class WheelSetup {
  /** Rotor turns per module turn: what tells a steer motor from a drive motor from a bystander. */
  static final double STEER_RATIO = TunerConstants.FrontLeft.SteerMotorGearRatio;
  static final double COUPLE_RATIO = TunerConstants.FrontLeft.CouplingGearRatio;
  /** The X2 family's coupling: 54 teeth over the pinion's. */
  static final double COUPLING_GEAR_TEETH = 54.0;
  /** A module has "moved" for the purpose of a verdict once it has turned this far. */
  private static final double MIN_MOVE_ROT = 20.0 / 360.0;
  /** How long the modules must be still before a window is judged. */
  private static final double SETTLE_S = 0.75;

  static final String[] MODULE_KEYS = {"FL", "FR", "BL", "BR"};
  private static final String SETUP = "Numbers/Setup/";

  private final SwerveDrivetrain<TalonFX, TalonFX, CANcoder> drivetrain;
  private final TalonFX[] driveMotors = new TalonFX[4];
  private final TalonFX[] steerMotors = new TalonFX[4];
  private final BooleanEntry zeroRequest;
  private final org.wpilib.networktables.StringEntry zeroOneRequest;
  private final BooleanEntry holdRequest;
  private final BooleanEntry resetDriveTurns;
  private boolean holding;
  /** Held by a bring-up mode for as long as it runs (Zero wheels here). */
  private volatile boolean heldByMode;
  private final SwerveRequest.Idle idle = new SwerveRequest.Idle();

  private final double[] lastAbs = new double[4];
  private final double[] continuous = new double[4];
  private final double[] windowStart = new double[4];
  private final double[] driveRotor = new double[4];
  private final double[] steerRotor = new double[4];
  private final double[] windowDrive = new double[4];
  private final double[] windowSteer = new double[4];
  private final double[] driveTurnsBase = new double[4];
  private final boolean[] moduleVerified = new boolean[4];
  private boolean steerSenseWarned = false;
  private double lastMotion;
  private boolean primed;
  private NeutralModeValue neutral;
  private String verdict =
      "Turn one module by hand a quarter turn and let go; the rotors that turn with it say whose it is";

  WheelSetup(SwerveDrivetrain<TalonFX, TalonFX, CANcoder> drivetrain) {
    this.drivetrain = drivetrain;
    for (int i = 0; i < 4; i++) {
      driveMotors[i] = drivetrain.getModule(i).getDriveMotor();
      steerMotors[i] = drivetrain.getModule(i).getSteerMotor();
    }
    NetworkTableInstance nt = NetworkTableInstance.getDefault();
    zeroRequest = nt.getBooleanTopic("/Catalyst/" + SETUP + "ZeroWheels").getEntry(false);
    zeroRequest.set(false);
    zeroOneRequest = nt.getStringTopic("/Catalyst/" + SETUP + "ZeroOneWheel").getEntry("");
    zeroOneRequest.set("");
    holdRequest = nt.getBooleanTopic("/Catalyst/" + SETUP + "CalibrationHold").getEntry(false);
    holdRequest.set(false);
    resetDriveTurns = nt.getBooleanTopic("/Catalyst/" + SETUP + "ResetDriveTurns").getEntry(false);
    resetDriveTurns.set(false);

    // Does the store survive a restart? A counter answers by itself - it is how X1's first attempt,
    // on WPILib Preferences, was caught reading nothing. Only on the robot: in simulation the file
    // would land in the project directory on every run and every test.
    double boots = Constants.storedOr("BOOT_COUNT", 0) + 1;
    if (RobotBase.isReal()) {
      Constants.store("BOOT_COUNT", boots);
    }
    CatalystLog.log(SETUP + "BootCount", boots);
    CatalystLog.log(SETUP + "Stored", Constants.storedSummary());
    for (int i = 0; i < 4; i++) {
      CatalystLog.log(SETUP + "ModuleCheck/" + NumbersDrivetrain.MODULE_NAMES[i], "not turned yet");
    }
    CatalystLog.log(SETUP + "ModuleCheck/Verified", 0.0);
    publishVerdict();
  }

  /** Every loop, enabled or not. Cheap: status signals already on the bus, one per device. */
  void periodic() {
    calibrationHold();
    neutralModes();
    double now = Timer.getTimestamp();

    boolean moving = false;
    for (int i = 0; i < 4; i++) {
      String name = NumbersDrivetrain.MODULE_NAMES[i];
      double abs = drivetrain.getModule(i).getEncoder().getAbsolutePosition().refresh().getValueAsDouble();
      double step = primed ? wrap(abs - lastAbs[i]) : 0.0;
      continuous[i] += step;
      lastAbs[i] = abs;
      if (Math.abs(step) > 0.5 / 360.0) {
        moving = true;
      }
      // The ROTOR, not getPosition(): a steer motor on fused CANcoder feedback reports the CANcoder
      // as its position, which always moves 1:1 with the module and says nothing about the motor.
      double drive = rotor(driveMotors[i], driveRotor[i]);
      double steer = rotor(steerMotors[i], steerRotor[i]);
      if (primed && (Math.abs(drive - driveRotor[i]) > 0.05 || Math.abs(steer - steerRotor[i]) > 0.05)) {
        moving = true;
      }
      driveRotor[i] = drive;
      steerRotor[i] = steer;
      if (!primed || resetDriveTurns.get()) {
        driveTurnsBase[i] = drive;
      }
      double turns = drive - driveTurnsBase[i];
      CatalystLog.log(SETUP + "Encoders/" + name + "Deg", abs * 360.0);
      CatalystLog.log(SETUP + "Modules/" + name + "/DriveRotorTurns", turns);
      CatalystLog.log(SETUP + "Modules/" + name + "/DriveRatioIfTenTurns", Math.abs(turns) / 10.0);
      CatalystLog.log(SETUP + "Modules/" + name + "/DriveConnected", driveMotors[i].isConnected());
      CatalystLog.log(SETUP + "Modules/" + name + "/SteerConnected", steerMotors[i].isConnected());
    }
    if (resetDriveTurns.get()) {
      resetDriveTurns.set(false);
    }

    if (!primed) {
      primed = true;
      lastMotion = now;
      startWindow();
    } else if (RobotState.isEnabled()) {
      // Judge hand turns only. Enabled, every module moves at once - that is the drive - and a window
      // judged then pins one encoder's motion on four motors and reports a MISMATCH that means
      // nothing (X1 raised four of them in its first minute of driving). Keep re-baselining.
      lastMotion = now;
      startWindow();
    } else if (moving) {
      lastMotion = now;
    } else if (now - lastMotion > SETTLE_S) {
      judgeWindow();
      startWindow();
    }

    // Writing magnet offsets moves every encoder reading at once without a wheel turning, and the
    // window judge cannot tell that from a hand turn. Unprime so the next loop re-baselines.
    if (zeroRequest.get()) {
      zeroRequest.set(false);
      primed = false;
      // Never on a field: this rewrites all four wheel zeros to wherever the wheels point, for good.
      if (!RobotState.isFMSAttached()) {
        zeroWheels(false);
      }
    }
    // One module only (FL, FR, BL or BR): after a CANcoder is replaced the other three keep their
    // calibrated zeros instead of being re-zeroed to wherever hands happen to hold them.
    String one = zeroOneRequest.get().trim().toUpperCase(java.util.Locale.ROOT);
    if (!one.isEmpty()) {
      zeroOneRequest.set("");
      primed = false;
      int module = java.util.Arrays.asList(MODULE_KEYS).indexOf(one);
      if (module < 0) {
        CatalystLog.log(SETUP + "ZeroResult", "Zero one wheel refused: name FL, FR, BL or BR, not " + one);
      } else if (!RobotState.isFMSAttached()) {
        zeroWheels(false, module);
      }
    }
  }

  private static double rotor(TalonFX motor, double previous) {
    return motor.isConnected() ? motor.getRotorPosition().refresh().getValueAsDouble() : previous;
  }

  // ------------------------------------------------------------------ the verdict

  private void startWindow() {
    System.arraycopy(continuous, 0, windowStart, 0, 4);
    System.arraycopy(driveRotor, 0, windowDrive, 0, 4);
    System.arraycopy(steerRotor, 0, windowSteer, 0, 4);
  }

  private void judgeWindow() {
    List<Integer> moved = new ArrayList<>();
    for (int i = 0; i < 4; i++) {
      if (Math.abs(continuous[i] - windowStart[i]) > MIN_MOVE_ROT) {
        moved.add(i);
      }
    }
    if (moved.isEmpty()) {
      return; // nothing happened in this window; the verdict stands
    }
    for (int m : moved) {
      checkModule(m, moved.size() == 1);
    }
    int verified = 0;
    for (boolean v : moduleVerified) {
      verified += v ? 1 : 0;
    }
    CatalystLog.log(SETUP + "ModuleCheck/Verified", (double) verified);
  }

  private void checkModule(int moved, boolean alone) {
    String module = NumbersDrivetrain.MODULE_NAMES[moved];
    double moduleTurns = continuous[moved] - windowStart[moved];

    // Which rotors turned with it, and how. All eight are compared, so a motor wired to the wrong
    // module shows up as the one that moved.
    List<Integer> steerLike = new ArrayList<>();
    List<Integer> driveLike = new ArrayList<>();
    StringBuilder ratios = new StringBuilder();
    for (int i = 0; i < 4; i++) {
      classify(NumbersDrivetrain.STEER_IDS[i], steerMotors[i], steerRotor[i] - windowSteer[i], moduleTurns,
          steerLike, driveLike, ratios);
      classify(NumbersDrivetrain.DRIVE_IDS[i], driveMotors[i], driveRotor[i] - windowDrive[i], moduleTurns,
          steerLike, driveLike, ratios);
    }

    int plannedSteer = NumbersDrivetrain.STEER_IDS[moved];
    int plannedDrive = NumbersDrivetrain.DRIVE_IDS[moved];
    double steerTurns = steerRotor[moved] - windowSteer[moved];
    double driveTurns = driveRotor[moved] - windowDrive[moved];
    if (alone) {
      // The measurements, from the module's own planned motors: meaningful only when it moved alone.
      double steerRatio = ratio(steerTurns, moduleTurns);
      double couplingRatio = ratio(driveTurns, moduleTurns);
      CatalystLog.log(SETUP + "Modules/" + module + "/SteerRatio", steerRatio);
      CatalystLog.log(SETUP + "Modules/" + module + "/CouplingRatio", couplingRatio);
      CatalystLog.log(SETUP + "Modules/" + module + "/ImpliedPinionTeeth", impliedPinionTeeth(couplingRatio));
      steerSense(moved, steerTurns, moduleTurns);
    }

    int encoder = NumbersDrivetrain.ENCODER_IDS[moved];
    String saw = String.format("encoder %d turned %+.0f deg;%s", encoder, moduleTurns * 360.0,
        ratios.length() == 0 ? " no rotor turned with it" : ratios.toString());
    boolean steerOk = alone
        ? steerLike.size() == 1 && steerLike.get(0) == plannedSteer
        : steerLike.contains(plannedSteer);
    boolean driveOk = alone
        ? driveLike.size() == 1 && driveLike.get(0) == plannedDrive
        : driveLike.contains(plannedDrive);
    String check;
    if (steerOk && driveOk) {
      check = "OK - steer " + plannedSteer + ", drive " + plannedDrive + " (" + saw + ")";
      moduleVerified[moved] = true;
    } else {
      check = "MISMATCH - plan says steer " + plannedSteer + ", drive " + plannedDrive + "; " + saw;
      moduleVerified[moved] = false;
    }
    CatalystLog.log(SETUP + "ModuleCheck/" + module, check);
    setVerdict(steerOk && driveOk
        ? module + " checks out (steer " + plannedSteer + ", drive " + plannedDrive + ")"
        : module + " does not match the plan: " + saw, steerOk && driveOk);
  }

  private static void classify(int id, TalonFX motor, double rotorTurns, double moduleTurns,
      List<Integer> steerLike, List<Integer> driveLike, StringBuilder ratios) {
    if (!motor.isConnected()) {
      return;
    }
    double r = ratio(rotorTurns, moduleTurns);
    switch (rotorKind(r)) {
      case STEER -> {
        steerLike.add(id);
        ratios.append(String.format(" %d steer-like %.1fx;", id, r));
      }
      case DRIVE -> {
        driveLike.add(id);
        ratios.append(String.format(" %d drive-like %.1fx;", id, r));
      }
      default -> { }
    }
  }

  /** What a rotor that turned {@code rotorPerModule} times per module turn is to that module. */
  enum RotorKind { STEER, DRIVE, BYSTANDER }

  /**
   * Steer if it turned about the steer ratio; drive if about the coupling ratio - a wide band, since
   * a wheel on the floor adds its own rolling to the drive rotor; otherwise a bystander.
   */
  static RotorKind rotorKind(double rotorPerModule) {
    if (rotorPerModule > STEER_RATIO * 0.7 && rotorPerModule < STEER_RATIO * 1.3) {
      return RotorKind.STEER;
    }
    if (rotorPerModule > COUPLE_RATIO * 0.4 && rotorPerModule < STEER_RATIO * 0.7) {
      return RotorKind.DRIVE;
    }
    return RotorKind.BYSTANDER;
  }

  /** Rotor turns per module turn, as a magnitude; NaN when the module did not turn. */
  static double ratio(double rotorTurns, double moduleTurns) {
    return Math.abs(moduleTurns) < 1e-9 ? Double.NaN : Math.abs(rotorTurns / moduleTurns);
  }

  /** The pinion a measured coupling ratio means on the X2 family (54 / teeth), to the nearest tooth. */
  static long impliedPinionTeeth(double couplingRatio) {
    return Double.isFinite(couplingRatio) && couplingRatio > 0
        ? Math.round(COUPLING_GEAR_TEETH / couplingRatio) : -1;
  }

  /**
   * Which way the steer motor counts against its CANcoder. A rotor position already carries the
   * motor's configured inversion, so with the right inversion it moves the same way the CANcoder does
   * when the module is turned by hand. Opposite means positive output drives the module away from
   * where the loop wants it: every module spins on enable.
   */
  private void steerSense(int module, double rotorTurns, double moduleTurns) {
    String key = SETUP + "ModuleCheck/" + NumbersDrivetrain.MODULE_NAMES[module] + "/SteerSense";
    if (Math.abs(rotorTurns) < 0.05) {
      CatalystLog.log(key, "unknown - the steer rotor did not turn");
      return;
    }
    if (Math.signum(rotorTurns) == Math.signum(moduleTurns)) {
      CatalystLog.log(key, "OK - steer counts with the encoder");
      return;
    }
    CatalystLog.log(key, "REVERSED - steer counts against the encoder");
    if (!steerSenseWarned) {
      steerSenseWarned = true;
      String text = "Steer direction reads reversed on " + NumbersDrivetrain.MODULE_NAMES[module]
          + ": the loop would spin this module. Check its encoder id is the one on this module, then"
          + " kSteerMotorInverted in TunerConstants, before enabling";
      System.out.println("[Numbers setup] " + text);
      AlertManager.getInstance().warning("Numbers setup", text);
    }
  }

  private void setVerdict(String text, boolean good) {
    if (text.equals(verdict)) {
      return;
    }
    verdict = text;
    System.out.println("[Numbers setup] " + text);
    if (good) {
      AlertManager.getInstance().info("Numbers setup", text);
    } else {
      AlertManager.getInstance().warning("Numbers setup", text);
    }
    publishVerdict();
  }

  private void publishVerdict() {
    CatalystLog.log(SETUP + "Verdict", verdict);
  }

  // ------------------------------------------------------------------ straight ahead

  /**
   * Make "where the wheels point now" read as zero on every CANcoder, now and after every boot, and
   * stop counting the offsets as placeholders.
   *
   * @param heldStill true only from a mode that holds the drivetrain uncommanded (Zero wheels here):
   *     otherwise this refuses while enabled, because a steering reference must not move under a
   *     driver
   */
  String zeroWheels(boolean heldStill) {
    return zeroWheels(heldStill, -1);
  }

  /** As {@link #zeroWheels(boolean)}, for every module ({@code only} -1) or that one module alone. */
  String zeroWheels(boolean heldStill, int only) {
    if (RobotState.isEnabled() && !heldStill) {
      String refused = "Zero wheels refused: disable the robot first, or use the Zero wheels here mode";
      AlertManager.getInstance().warning("Numbers setup", refused);
      CatalystLog.log(SETUP + "ZeroResult", refused);
      return refused;
    }
    StringBuilder sb = new StringBuilder(only < 0 ? "Wheels zeroed:" : "Wheel zeroed:");
    for (int i = 0; i < 4; i++) {
      if (only >= 0 && i != only) continue;
      CANcoder encoder = drivetrain.getModule(i).getEncoder();
      String key = TunerConstants.OFFSET_KEYS[i];
      double reading = encoder.getAbsolutePosition().refresh().getValueAsDouble();
      MagnetSensorConfigs magnet = new MagnetSensorConfigs();
      StatusCode read = encoder.getConfigurator().refresh(magnet);
      if (!read.isOK()) {
        sb.append(' ').append(key).append(" FAILED (").append(read.getName()).append(')');
        continue;
      }
      // The reading already includes the offset in force; the new offset moves it to zero.
      double offset = wrap(magnet.MagnetOffset - reading);
      StatusCode wrote = encoder.getConfigurator().apply(magnet.withMagnetOffset(offset));
      if (wrote.isOK()) {
        Constants.measured(key, offset);
        sb.append(String.format(" %s %+.4f rot;", key, offset));
      } else {
        sb.append(String.format(" %s FAILED (apply %s);", key, wrote.getName()));
      }
    }
    primed = false;
    CatalystLog.log(SETUP + "Stored", Constants.storedSummary());
    String result = sb.toString();
    System.out.println("[Numbers setup] " + result);
    AlertManager.getInstance().info("Numbers setup", result);
    CatalystLog.log(SETUP + "ZeroResult", result);
    return result;
  }

  // ------------------------------------------------------------------ calibration hold

  /** Hold the drivetrain uncommanded and coasting for as long as a bring-up mode says so. */
  void holdForMode(boolean hold) {
    heldByMode = hold;
  }

  /**
   * An auto asks to glide: coast from now until teleop, so a robot still driving when auto ends rolls
   * on to its end point instead of braking. Coast only in auto and the few seconds after it; never
   * once teleop is enabled, and a new auto or teleop clears it.
   */
  void glideAfterAuto(boolean glide) {
    glideRequested = glide;
  }

  private volatile boolean glideRequested;
  private double lastAutonomousEnabledAt = Double.NEGATIVE_INFINITY;
  /** Longer than the auto-to-teleop gap, short enough that a robot left disabled brakes again. */
  static final double GLIDE_AFTER_AUTO_S = 5.0;

  /** Whether the drivetrain should coast for an auto's glide right now. */
  static boolean gliding(boolean requested, boolean autonomousEnabled, boolean teleopEnabled,
      double now, double lastAutonomousEnabledAt) {
    return requested && !teleopEnabled
        && (autonomousEnabled || now - lastAutonomousEnabledAt <= GLIDE_AFTER_AUTO_S);
  }

  /**
   * Hold the modules still even when the robot is enabled: {@code Setup/CalibrationHold} true keeps
   * the drivetrain in coast and uncommanded, so the steer loop cannot act while wheels are lined up
   * by hand. It turns itself off on a disable, so it can never be left on and quietly stop the robot
   * driving at the wrong moment.
   */
  private void calibrationHold() {
    boolean want = holdRequest.get();
    if (want && !RobotState.isEnabled()) {
      holdRequest.set(false);
      want = false;
    }
    want |= heldByMode;
    if (want != holding) {
      holding = want;
      CatalystLog.log(SETUP + "CalibrationHold", holding);
      AlertManager.getInstance().info("Numbers setup",
          holding ? "Calibration hold ON - modules will not steer" : "Calibration hold off");
    }
    if (holding) {
      // Idle sends the modules nothing: no steer setpoint, no drive setpoint, nothing for a loop to
      // chase, so they go neutral.
      drivetrain.setControl(idle);
    }
  }

  // ------------------------------------------------------------------ neutral modes

  /*
   * Phoenix's config writes block until each motor acknowledges - up to 100 ms apiece - and on X1
   * this ran on the robot loop at every enable and disable: the loop took 146-171 ms at those edges,
   * the robot answered its new mode 0.2 s late, and odometry went stale just as the robot started to
   * move. The write goes to a thread of its own; one thread, so writes land in the order asked.
   */
  private final ExecutorService neutralWriter =
      Executors.newSingleThreadExecutor(task -> {
        Thread thread = new Thread(task, "numbers-neutral-mode");
        thread.setDaemon(true);
        return thread;
      });

  private void neutralModes() {
    // Match disable must brake. Coast is reserved for an explicitly selected calibration hold, and
    // for an auto's glide through the auto-to-teleop gap.
    double now = Timer.getTimestamp();
    if (RobotState.isAutonomousEnabled()) lastAutonomousEnabledAt = now;
    if (RobotState.isTeleopEnabled()) glideRequested = false;
    boolean glide = gliding(glideRequested, RobotState.isAutonomousEnabled(), RobotState.isTeleopEnabled(),
        now, lastAutonomousEnabledAt);
    CatalystLog.log(SETUP + "AutoGlide", glide);
    NeutralModeValue want = holding || glide ? NeutralModeValue.Coast : NeutralModeValue.Brake;
    if (want != neutral) {
      neutralWriter.execute(() -> {
        StatusCode result = StatusCode.OK;
        for (int attempt = 0; attempt < 3; attempt++) {
          result = drivetrain.configNeutralMode(want);
          if (result.isOK()) break;
        }
        CatalystLog.log(SETUP + "NeutralModeApplied", result.isOK() ? want.name() : "UNKNOWN");
        CatalystLog.log(SETUP + "NeutralModeError", result.isOK() ? "" : result.getName());
      });
      neutral = want;
      CatalystLog.log(SETUP + "NeutralMode", want.name());
    }
  }

  /** Shortest signed distance in rotations, for encoder deltas across the +-0.5 seam. */
  static double wrap(double rotations) {
    double r = rotations % 1.0;
    if (r >= 0.5) {
      r -= 1.0;
    } else if (r < -0.5) {
      r += 1.0;
    }
    return r;
  }
}
