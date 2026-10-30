package frc.robot.shooter;

import frc.lib.catalyst.util.InterpolatingTable;

/**
 * Tuning constants and lookup tables for the {@link Shooter}.
 *
 * <p>The initial lookup tables and control settings came from team581's {@code
 * frc.robot.shooter.ShooterConfig} (comp-bot, 2026). Where 581 exposed a value through a live NT
 * tuning surface ({@code DogLog.tunable(...)} or {@code TunableInterpolatingDoubleTreeMap}), the initial
 * port kept baseline values as {@code static final} constants / Catalyst {@link
 * InterpolatingTable}. Numbers adds bounded, file-backed RPM trim, hood offset and gain settings;
 * the shop-derived defaults and measured tables below remain the starting values.
 *
 * <p>UNITS: every RPM table and every {@code *_RPM} constant is in ROTATIONS PER MINUTE, exactly as
 * 581 authored them. The {@link Shooter} actuator API is in RPS, so the manager that reads these
 * tables must convert at the boundary ({@code rpm / 60.0 -> rps}). Distances are meters; time-of-
 * flight is seconds; feedforward and current limits are amps.
 *
 * <p>NOT ported (581 dead/vestigial code, per the shooter spec): {@code GP_DETECT_CURRENT_THRESHOLD},
 * {@code TEST_VOLTAGE}, {@code TURBO_MODE_FF_CURRENT} (all declared-but-never-read), the MotionMagic
 * configs (velocity loop never uses them), and the quadratic {@code PolynomialRegression} models
 * (both {@code REGRESSION_MODEL} feature flags ship FALSE, so the tables are the shipped path —
 * Catalyst {@link InterpolatingTable#get} clamps to endpoints, which matches 581's
 * {@code InterpolatingDoubleTreeMap}). The aiming geometry statics ({@code SHOOTER_TO_ROBOT},
 * {@code calculateAimingAngle}, {@code getShooterPose}, {@code getShooterSpeeds}) are the aiming
 * task's concern and depend on {@code com.team581.math.MathHelpers}; Catalyst supplies {@code
 * AimingSolver} for that path, so they are intentionally absent here.
 */
public final class ShooterConfig {
  private ShooterConfig() {}

  // ===========================================================================
  // Closed-loop gains — 581 ShooterConfig.TOP_RIGHT_MOTOR_CONFIG Slot0
  // ===========================================================================
  // Torque-current FOC units (NOT voltage): kP is amps per rps of error, kS is
  // amps, kV is amps per rps. In 581 the three OTHER motors carry kP=0/kV=0
  // because they are Phoenix Followers and their gains are inert; in this port
  // there is exactly one closed loop (the CAN 33 leader), so only these gains
  // exist at all.
  // 581's kP is 14. Numbers changed it to 3 after the October 7 recorded hunting. Phoenix's native
  // loop runs at 1 kHz; the historical 23/100 ms estimates describe mechanical response at the old
  // 0.0039 kg m^2 inertia, not the PID update period. Added steel increases reflected inertia about
  // 2.82x. These unchanged defaults still require loaded hardware validation.
  public static final double KP = 3.0;
  public static final double KS = 6.4;
  public static final double KV = 0.13;

  // ===========================================================================
  // Simulation-only voltage gains — NOT part of 581's port.
  // ===========================================================================
  // Phoenix's 2027 sim (as of alpha-6) never settles a torque-current FOC velocity request at its
  // setpoint under HAL simulation: FlywheelMechanismSimTest and ShootSequenceSimTest both show the
  // wheel parked near (not at) target with atSpeed() permanently false. Numbers' real motors are Pro
  // licensed and keep running torque-current FOC on the robot; only RobotBase.isSimulation() (in
  // Shooter's constructor) switches to a plain VelocityVoltage request with the gains below instead.
  //
  // Independent legacy voltage-model baseline for sequencing tests; these are not equivalent to
  // hardware KP/KS/KV. R=12/366 ohm, Ke=(12-R*2)/100≈0.119344 V/rps. SIM_KP_VOLTS/R≈14 A/rps,
  // whereas hardware KP is 3. Including target back-EMF in voltage kV adds another Ke/R≈3.64 A/rps
  // of error feedback in a simple unsaturated DC model. The simulated default command also omits
  // additive shot feedforward. ShooterGainTuning converts live gain deltas using R while preserving
  // this baseline. Neither passing HAL sequences nor that conversion validates loaded hardware
  // tracking. Tests use separate JVMs to avoid shared HAL/scheduler state.
  public static final double SIM_KP_VOLTS = 0.4590; // V per rps of error
  public static final double SIM_KS_VOLTS = 0.2098; // V
  public static final double SIM_KV_VOLTS = 0.1236; // V per rps

  // ===========================================================================
  // Current limits — 581 ShooterConfig.createMotorConfig()
  // ===========================================================================
  /**
   * Baseline supply current limit (A). Numbers overrides it per PowerManager state (50 A
   * scoring/feeding, 30 A turbo); this is only the build-time floor.
   */
  public static final double SUPPLY_CURRENT_LIMIT = 25.0;

  public static final double STATOR_CURRENT_LIMIT = 150.0;

  /** Peak torque current for the FOC velocity request (A) — 581 TorqueCurrentConfigs. */
  // 581 allow 200 A each way. Four motors at 116 A took the battery to 9.3 V on one spin-up here
  // (2026-10-07), and this drum is at speed in a fifth of a second on far less.
  public static final double PEAK_FORWARD_TORQUE_CURRENT = 80.0;

  public static final double PEAK_REVERSE_TORQUE_CURRENT = -40.0;

  // ===========================================================================
  // atGoal tolerances (RPM) and debounce — 581 ShooterConfig
  // ===========================================================================
  /** PREPARE_SCORE tolerance: tight, gates entry into SCORE. */
  public static final double RPM_TOLERANCE = 50.0;

  /** Large target steps reset stale speed readiness; separate from the loaded scoring window. */
  public static final double TARGET_CHANGE_RESET_RPM = 300.0;

  /** Active scoring underspeed allowance; debounce bridges brief impacts, not sustained droop. */
  public static final double RPM_TOLERANCE_ACTIVELY_SHOOTING = 100.0;

  /** Active scoring overspeed allowance; a load impact does not justify a sustained fast shot. */
  public static final double RPM_TOLERANCE_SCORING_OVERSPEED = RPM_TOLERANCE;

  /** Manual close shot selected by the operator; independent of pose and moving-shot range. */
  public static final double FORCE_SCORING_DISTANCE_METERS = 1.42;

  /** Shuttle entry must reach the distance-table speed before transport starts. */
  public static final double RPM_TOLERANCE_PREPARING_FEED = 100.0;

  /** Loaded shuttle tolerance; persistent larger dips pause transport until the wheel recovers. */
  public static final double RPM_TOLERANCE_FEEDING = 300.0;

  /**
   * atGoal debounce window (s), applied falling-edge, sized for a 15 balls-per-second cadence so a
   * momentary RPM dip from a ball passing through does not read as "not at goal" (581).
   */
  public static final double AT_GOAL_DEBOUNCE_SECONDS = 1.0 / 15.0;

  // ===========================================================================
  // Setpoint constants (RPM) — 581 ShooterConfig
  // ===========================================================================
  /** Warm-idle speed. 581 idles at 750; 250 on this robot, the drive team's choice of 2026-10-07. */
  public static final double IDLE_RPM = 250.0;

  /**
   * The flywheel's diameter on the robot the tables below were measured on (581's: a 4 in roller), and
   * on this one. A ball leaves at a share of the roller's surface speed, and surface speed is RPM times
   * radius, so the same shot from a different roller wants the tables' RPM times {@code REFERENCE /
   * OURS}: a 3 in roller needs 4/3 the RPM. The distances, hood angles and times of flight stay as they
   * are - the ball is doing the same thing.
   *
   * <p>Numbers' CAD (the 2026-09-17 export) has a 4 in roller, the same as 581's, so this is 1.0 until
   * someone measures a different one on the robot. It does not account for a different squeeze on the
   * ball or a different exit angle; that is what {@link #rpmTrim()} is for.
   */
  //
  // The rollers on Numbers' shooter, weighed and measured by the team (2026-10-07): one large, 4 in
  // across and 3.249 lb; two medium, 2 in and 0.813 lb each; three small, 1.5 in and 0.603 lb each. The
  // large one is the flywheel the ball leaves from, and it is 581's size, so the tables stand as they
  // are. What the weights say is how much the wheel slows for each ball, which the tables do not:
  //
  //   taken as solid cylinders (I = m r^2 / 2): large 0.0019 kg m^2, medium 0.00012 each, small 0.00005
  //   each. If the smaller ones are geared to the large one's surface speed they turn 2 and 2.67 times as
  //   fast and count 4 and 7.1 times as much: about 0.0039 kg m^2 in all at the flywheel. (A hollow
  //   roller of the same weight is up to twice this.)
  //   At 1600 RPM that is about 55 J stored. A Fuel leaving at 7 m/s carries about 5.5 J, and more with
  //   spin: each ball takes roughly a tenth of it, 5 to 6 percent of the speed, and four abreast a
  //   fifth - unless the motors put it back first, which is what FEEDER_CURRENT_TO_SHOOTER_FEED_FORWARD
  //   is for. A volley that falls short on its later balls wants more feedforward, not more RPM.
  public static final double DRUM_ROLLER_INERTIA_KG_M2 = 0.0039;
  // Thomas's added 4 in x 0.5 in, 0.98 lb 316 stainless flywheel, October 8:
  // specified inertia 2.7 lb*in^2 = 0.0007901270642588401 kg*m^2. The steel wheel spins
  // THREE TIMES FASTER than the drum, so its inertia reflected to the drum is J * 3^2.
  // This is an extra inertia shaft; the drum/motor speed conversion remains 1:1.
  public static final double ADDED_STEEL_FLYWHEEL_INERTIA_KG_M2 = 0.0007901270642588401;
  public static final double STEEL_FLYWHEEL_TO_DRUM_SPEED_RATIO = 3.0;
  public static final double FLYWHEEL_INERTIA_KG_M2 = DRUM_ROLLER_INERTIA_KG_M2
      + ADDED_STEEL_FLYWHEEL_INERTIA_KG_M2
          * STEEL_FLYWHEEL_TO_DRUM_SPEED_RATIO * STEEL_FLYWHEEL_TO_DRUM_SPEED_RATIO;

  public static final double REFERENCE_FLYWHEEL_DIAMETER_IN = 4.0;
  public static final double FLYWHEEL_DIAMETER_IN = 4.0;

  public static final String RPM_TRIM_KEY = "/Catalyst/Numbers/Shooter/RpmTrim";
  public static final String HOOD_OFFSET_KEY = "/Catalyst/Numbers/Shooter/HoodOffsetDeg";
  public static final String NEAR_RPM_TRIM_KEY = "/Catalyst/Numbers/Shooter/NearRpmTrim";
  public static final String FAR_RPM_TRIM_KEY = "/Catalyst/Numbers/Shooter/FarRpmTrim";
  /** Small scoring correction; independent of the global trim used by shuttling. */
  public static final String SCORE_RPM_TRIM_KEY = "/Catalyst/Numbers/Shooter/ScoreRpmTrim";
  public static final double DEFAULT_SCORE_RPM_TRIM = 1555.0 / 1560.0;
  /** Additional small correction in RPM, independent of measured knots and shuttle tuning. */
  public static final String SCORE_RPM_OFFSET_KEY = "/Catalyst/Numbers/Shooter/ScoreRpmOffset";
  public static final double DEFAULT_SCORE_RPM_OFFSET = -7.5;
  public static final String FEED_RPM_TRIM_KEY = "/Catalyst/Numbers/Shooter/FeedRpmTrim";
  /** Temporary scoring target in RPM; zero restores the unchanged table and saved trims. */
  public static final String MANUAL_SCORE_RPM_KEY = "/Catalyst/Numbers/Shooter/ManualScoreRpm";
  public static final double MANUAL_SCORE_MIN_RPM = 800.0;
  public static final double MANUAL_SCORE_MAX_RPM = 3000.0;
  public static final int TUNED_POINT_COUNT = 4;
  private static final org.wpilib.networktables.NetworkTableEntry[] TUNED_DISTANCES =
      new org.wpilib.networktables.NetworkTableEntry[TUNED_POINT_COUNT];
  private static final org.wpilib.networktables.NetworkTableEntry[] TUNED_RPMS =
      new org.wpilib.networktables.NetworkTableEntry[TUNED_POINT_COUNT];
  private static final org.wpilib.networktables.NetworkTableEntry MANUAL_SCORE_RPM =
      org.wpilib.networktables.NetworkTableInstance.getDefault().getEntry(MANUAL_SCORE_RPM_KEY);
  private static final org.wpilib.networktables.NetworkTableEntry RPM_TRIM =
      org.wpilib.networktables.NetworkTableInstance.getDefault().getEntry(RPM_TRIM_KEY);
  private static final org.wpilib.networktables.NetworkTableEntry HOOD_OFFSET =
      org.wpilib.networktables.NetworkTableInstance.getDefault().getEntry(HOOD_OFFSET_KEY);
  private static final org.wpilib.networktables.NetworkTableEntry NEAR_RPM_TRIM =
      org.wpilib.networktables.NetworkTableInstance.getDefault().getEntry(NEAR_RPM_TRIM_KEY);
  private static final org.wpilib.networktables.NetworkTableEntry FAR_RPM_TRIM =
      org.wpilib.networktables.NetworkTableInstance.getDefault().getEntry(FAR_RPM_TRIM_KEY);
  private static final org.wpilib.networktables.NetworkTableEntry FEED_RPM_TRIM =
      org.wpilib.networktables.NetworkTableInstance.getDefault().getEntry(FEED_RPM_TRIM_KEY);
  private static final org.wpilib.networktables.NetworkTableEntry SCORE_RPM_TRIM =
      org.wpilib.networktables.NetworkTableInstance.getDefault().getEntry(SCORE_RPM_TRIM_KEY);

  private static final org.wpilib.networktables.NetworkTableEntry SCORE_RPM_OFFSET =
      org.wpilib.networktables.NetworkTableInstance.getDefault().getEntry(SCORE_RPM_OFFSET_KEY);

  static {
    SCORE_RPM_OFFSET.setDefaultDouble(DEFAULT_SCORE_RPM_OFFSET);
    RPM_TRIM.setDefaultDouble(1.0);
    HOOD_OFFSET.setDefaultDouble(0.0);
    NEAR_RPM_TRIM.setDefaultDouble(1.0);
    FAR_RPM_TRIM.setDefaultDouble(1.0);
    FEED_RPM_TRIM.setDefaultDouble(1.0);
    SCORE_RPM_TRIM.setDefaultDouble(DEFAULT_SCORE_RPM_TRIM);
    MANUAL_SCORE_RPM.setDefaultDouble(0.0);
    for (int i = 0; i < TUNED_POINT_COUNT; i++) {
      TUNED_DISTANCES[i] = org.wpilib.networktables.NetworkTableInstance.getDefault().getEntry(tunedDistanceKey(i));
      TUNED_RPMS[i] = org.wpilib.networktables.NetworkTableInstance.getDefault().getEntry(tunedRpmKey(i));
      TUNED_DISTANCES[i].setDefaultDouble(0.0);
      TUNED_RPMS[i].setDefaultDouble(0.0);
    }
  }

  public static String tunedDistanceKey(int slot) { return "/Catalyst/Numbers/Shooter/TunedDistanceMeters" + slot; }
  public static String tunedRpmKey(int slot) { return "/Catalyst/Numbers/Shooter/TunedRpm" + slot; }

  /** A pair is accepted together; empty, partial and nonfinite measurements never change the table. */
  public static boolean validTunedPoint(double distanceM, double rpm) {
    return Double.isFinite(distanceM) && distanceM >= 1.0 && distanceM <= 6.0
        && Double.isFinite(rpm) && rpm >= 800.0 && rpm <= 3000.0;
  }

  public static double baseScoringRpm(double distanceM) {
    double[] distances = new double[TUNED_POINT_COUNT];
    double[] rpms = new double[TUNED_POINT_COUNT];
    for (int i = 0; i < TUNED_POINT_COUNT; i++) {
      distances[i] = TUNED_DISTANCES[i].getDouble(0.0);
      rpms[i] = TUNED_RPMS[i].getDouble(0.0);
    }
    return interpolateScoringRpm(distanceM, distances, rpms);
  }

  /** Measured points interpolate across their span; the original knots remain outside that span. */
  static double interpolateScoringRpm(double distanceM, double[] distances, double[] rpms) {
    if (!Double.isFinite(distanceM)) return Double.NaN;
    var measured = new java.util.TreeMap<Double, Double>();
    for (int i = 0; i < Math.min(TUNED_POINT_COUNT, Math.min(distances.length, rpms.length)); i++) {
      if (!validTunedPoint(distances[i], rpms[i])) continue;
      Double close = measured.floorKey(distances[i] + 1e-6);
      if (close != null && Math.abs(close - distances[i]) <= 1e-6) measured.remove(close);
      measured.put(distances[i], rpms[i]); // A later slot deterministically replaces a duplicate.
    }
    if (measured.isEmpty()) return DISTANCE_TO_SCORE_RPM.get(distanceM);
    var points = new java.util.TreeMap<Double, Double>();
    double[] baselineDistances = {1.42, 2.79, 3.46, 4.92};
    for (double baselineDistance : baselineDistances) {
      if (baselineDistance < measured.firstKey() - 1e-6 || baselineDistance > measured.lastKey() + 1e-6)
        points.put(baselineDistance, DISTANCE_TO_SCORE_RPM.get(baselineDistance));
    }
    points.putAll(measured);
    var low = points.floorEntry(distanceM);
    var high = points.ceilingEntry(distanceM);
    if (low == null) return points.firstEntry().getValue();
    if (high == null) return points.lastEntry().getValue();
    if (Double.compare(low.getKey(), high.getKey()) == 0) return low.getValue();
    double fraction = (distanceM - low.getKey()) / (high.getKey() - low.getKey());
    return low.getValue() + (high.getValue() - low.getValue()) * fraction;
  }

  /** Nonpersistent field-tuning override. Auto always uses the baseline; normal shot guards remain. */
  public static double manualScoringRpm(double baselineRpm, boolean autonomous) {
    double override = manualScoreRpm();
    return !autonomous && override > 0.0 ? override : baselineRpm;
  }

  public static double manualScoreRpm() {
    return safeManualScoreRpm(MANUAL_SCORE_RPM.getDouble(0.0));
  }

  /** An autonomous period ends practice tuning so the following teleop cannot inherit it. */
  public static void clearManualScoringRpm() {
    if (MANUAL_SCORE_RPM.getDouble(0.0) != 0.0) MANUAL_SCORE_RPM.setDouble(0.0);
  }

  static double safeManualScoreRpm(double value) {
    return Double.isFinite(value) && value > 0.0
        ? Math.clamp(value, MANUAL_SCORE_MIN_RPM, MANUAL_SCORE_MAX_RPM) : 0.0;
  }

  /**
   * The last few percent, by hand: every scoring and feeding RPM is multiplied by this, live on
   * {@code /Catalyst/Numbers/Shooter/RpmTrim}. Shots landing short want it above 1. Held to 0.7 to 1.4
   * so a slip of the finger is not a 9000 RPM flywheel. Numbers saves this separately from calibration.
   */
  public static double rpmTrim() {
    double value = RPM_TRIM.getDouble(1.0);
    return Double.isFinite(value) ? Math.clamp(value, 0.7, 1.4) : 1.0;
  }

  /** Applied to shot table angles only; hood idle/homing and physical limits remain unchanged. */
  public static double hoodOffsetDeg() {
    double value = HOOD_OFFSET.getDouble(0.0);
    return Double.isFinite(value) ? Math.clamp(value, -5.0, 5.0) : 0.0;
  }

  /** What a table's RPM becomes on this robot: the roller's size, then the hand trim. */
  public static double onThisRobot(double tableRpm) {
    return tableRpm * (REFERENCE_FLYWHEEL_DIAMETER_IN / FLYWHEEL_DIAMETER_IN) * rpmTrim();
  }

  /** Separate near/far corrections interpolate across the existing 1.42–4.92 m score table. */
  public static double scoringRpm(double distanceM) {
    return baseScoringRpm(distanceM) * scoringCorrectionMultiplier(distanceM) + scoreRpmOffset();
  }

  /** Subtract scoreRpmOffset, then divide by this when saving a measured base knot. */
  public static double scoringCorrectionMultiplier(double distanceM) {
    double fraction = Double.isFinite(distanceM) ? Math.clamp((distanceM - 1.42) / 3.5, 0.0, 1.0) : 0.0;
    double near = safeTrim(NEAR_RPM_TRIM, 1.4);
    double far = safeTrim(FAR_RPM_TRIM, 1.4);
    return (REFERENCE_FLYWHEEL_DIAMETER_IN / FLYWHEEL_DIAMETER_IN) * rpmTrim()
        * (near + (far - near) * fraction) * scoreRpmTrim();
  }

  public static double scoreRpmOffset() {
    double value = SCORE_RPM_OFFSET.getDouble(DEFAULT_SCORE_RPM_OFFSET);
    return Double.isFinite(value) ? Math.clamp(value, -100.0, 100.0) : DEFAULT_SCORE_RPM_OFFSET;
  }

  public static double scoreRpmTrim() {
    double value = SCORE_RPM_TRIM.getDouble(DEFAULT_SCORE_RPM_TRIM);
    return Double.isFinite(value) ? Math.clamp(value, 0.7, 1.4) : DEFAULT_SCORE_RPM_TRIM;
  }

  /** Shuttle correction is independent of the near/far scoring corrections. */
  public static double feedingRpm(double distanceM) {
    return onThisRobot(DISTANCE_TO_FEEDING_RPM.get(distanceM)) * safeTrim(FEED_RPM_TRIM, 1.6);
  }

  private static double safeTrim(org.wpilib.networktables.NetworkTableEntry entry, double max) {
    double value = entry.getDouble(1.0);
    return Double.isFinite(value) ? Math.clamp(value, 0.7, max) : 1.0;
  }

  /** DS pit-mode override applied to BOTH shooting and feeding RPM after the distance lookup. */
  public static final double PIT_FUNCTIONALITY_RPM = 800.0;

  /** Hard clamp applied to both shooting and feeding RPM (581 {@code Math.min(MAX_SAFE_RPM, ...)}). */
  public static final double MAX_SAFE_RPM = 6000.0;

  // ===========================================================================
  // Feeder-current feedforward floor gating — 581 Shooter.collectInputs()
  // ===========================================================================
  // The base feedforward is always FEEDER_CURRENT_TO_SHOOTER_FEED_FORWARD.get(feederCurrentAmps).
  // In SCORE / FEED ONLY, the manager raises a time-limited FLOOR over the table for the first
  // moments after entering the state (seconds measured from the last transition):
  //
  //   if (secondsInState <= 0.7 && hopperFull) ff = max(table.get(A), FULL_HOPPER_INITIAL_FF /*20*/)
  //   else if (secondsInState <= 0.1)          ff = max(table.get(A), LOW_HOPPER_INITIAL_FF  /*15*/)
  //   else                                     ff = table.get(A)
  //
  // In every OTHER state ff = table.get(A) with no floor, and IDLE forces ff = 0.0 (the only state
  // that zeroes it). Branch ORDER is load-bearing: once past 0.7 s the second branch is also false,
  // so the value degrades straight to the raw table. This whole block lives in the manager (the
  // Shooter takes the finished value via setFeedforwardAmps); these constants are its inputs.
  /** Feedforward floor (A) for the first {@link #FULL_HOPPER_FF_WINDOW_SECONDS} of SCORE/FEED when the hopper is full. */
  public static final double FULL_HOPPER_INITIAL_FF = 20.0;

  public static final double FULL_HOPPER_FF_WINDOW_SECONDS = 0.7;

  /**
   * Feedforward floor (A) for the first {@link #LOW_HOPPER_FF_WINDOW_SECONDS} of SCORE/FEED
   * otherwise. (581's field is spelled {@code LOW_HOPPER_INITIAL_FFF} — three F's, a typo; the value
   * is ported verbatim, the name is corrected.)
   */
  public static final double LOW_HOPPER_INITIAL_FF = 15.0;

  public static final double LOW_HOPPER_FF_WINDOW_SECONDS = 0.1;

  /**
   * Bounded shortfall assist, separate from the calibrated RPM and native gains. October 11 logs
   * show 200--300 RPM impact deficits followed by roughly 0.4 s recovery pauses. Increase this
   * assist modestly; it vanishes at target and retains every native supply/stator/peak limit.
   * This improves the approach to speed, not the already current-limited part of a cold spin-up.
   */
  public static final double RECOVERY_ASSIST_AMPS_PER_RPS = 5.0;
  public static final double RECOVERY_ASSIST_MAX_AMPS = 18.0;

  public static double recoveryAssistAmps(double measuredRpm, double targetRpm) {
    if (!Double.isFinite(measuredRpm) || !Double.isFinite(targetRpm) || targetRpm <= 0.0) return 0.0;
    return Math.clamp((targetRpm - measuredRpm) / 60.0 * RECOVERY_ASSIST_AMPS_PER_RPS,
        0.0, RECOVERY_ASSIST_MAX_AMPS);
  }

  /**
   * Feeder current predicts ball load, but a pinched feeder or a gap between balls is not actual
   * flywheel load. Do not keep pushing a wheel already above its calibrated target. Preserve all
   * requested load/recovery assist at and below target; fade it out over the existing 50 RPM entry
   * window above target. Native velocity control and current limits remain authoritative.
   */
  public static double limitShotFeedforwardAmps(double requestedAmps, double measuredRpm,
      double targetRpm) {
    if (!Double.isFinite(requestedAmps) || !Double.isFinite(measuredRpm)
        || !Double.isFinite(targetRpm) || targetRpm <= 0.0) return 0.0;
    double scale = Math.clamp(1.0 - Math.max(0.0, measuredRpm - targetRpm) / RPM_TOLERANCE,
        0.0, 1.0);
    return Math.max(0.0, requestedAmps) * scale;
  }

  /**
   * Ball travel time feeder-to-shooter (s). Not used inside the Shooter — RobotManager passes it as
   * the lookahead to {@code swerve.atGoal(...)} in every score/feed gate. 581 comment: "Calculated
   * from average of CAPIN logs": 0.15 s on 581's comp bot of 2026-09-18 (0.25 s in July).
   */
  public static final double FEEDER_TO_SHOOTER_TRAVEL_TIME = 0.15;

  // ===========================================================================
  // Lookup tables — 581 ShooterConfig, entries VERBATIM
  // ===========================================================================
  // Catalyst InterpolatingTable is backed by a TreeMap, so add() order does not affect lookups;
  // 581's source order is preserved below for traceability. get() CLAMPS to the nearest endpoint
  // outside the table's range (it never extrapolates), matching 581's InterpolatingDoubleTreeMap.

  /**
   * Feeder average stator current (A) -&gt; shooter torque-current feedforward (A), as 581's comp
   * bot had it on 2026-09-18. Sorted: 0A-&gt;0, 20A-&gt;10, 30A-&gt;24, 50A-&gt;27. (July's port had a
   * 0..20 A deadband and less above it: 20A-&gt;0, 30A-&gt;15, 50A-&gt;22.)
   */
  public static final InterpolatingTable FEEDER_CURRENT_TO_SHOOTER_FEED_FORWARD =
      new InterpolatingTable().add(0.0, 0.0).add(50.0, 27.0).add(20.0, 10.0).add(30.0, 24.0);

  /**
   * Distance (m) -&gt; scoring flywheel RPM. Clamps to the endpoints outside [1.42, 4.92]. Sorted:
   * 1.42m-&gt;1350, 2.79m-&gt;1560, 3.46m-&gt;1610, 4.92m-&gt;1900.
   */
  public static final InterpolatingTable DISTANCE_TO_SCORE_RPM =
      new InterpolatingTable().add(4.92, 1900.0).add(3.46, 1610.0).add(2.79, 1560.0).add(1.42, 1350.0);

  /**
   * Distance (m) -&gt; feeding flywheel RPM, as 581's comp bot had it on 2026-09-18: 8.71 m lowered
   * from July's 2500 RPM to 2300.
   */
  public static final InterpolatingTable DISTANCE_TO_FEEDING_RPM =
      new InterpolatingTable().add(6.0, 1500.0).add(8.71, 2300.0).add(13.6, 2500.0);

  /**
   * Distance (m) -&gt; scoring time of flight (s), with 581's source comments. NON-MONOTONIC: TOF
   * DROPS from 1.233 s at 2.42 m to 1.148 s at 3.54 m — these are measured field values, do not
   * "smooth" or reorder them.
   */
  public static final InterpolatingTable DISTANCE_TO_SCORE_TOF =
      new InterpolatingTable()
          .add(1.36, 1.017) // near
          .add(2.42, 1.233) // tower
          .add(3.54, 1.148) // trench
          .add(5.5, 1.348); // corner

  /**
   * Distance (m) -&gt; feeding time of flight (s), at full 581 precision. Also NON-MONOTONIC (dips
   * at 8.71 m). Measured values — preserve exactly.
   */
  public static final InterpolatingTable DISTANCE_TO_FEED_TOF =
      new InterpolatingTable().add(6.0, 1.305555556).add(8.71, 1.275555556).add(13.6, 1.530952381);
}
