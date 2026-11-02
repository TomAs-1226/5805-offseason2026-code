package frc.robot.localization;

/**
 * How far Numbers can trust its own pose, as one level every automatic behaviour asks before it acts.
 *
 * <p>This answers the two questions 581's RobotManager asks its HealthManager and Localization
 * ({@code isLocalizationHealthy()}, {@code isTrustworthy()}), which the port had stubbed true, so the
 * FALLBACK pipelines could never run and the robot would shoot from a pose nothing had confirmed.
 *
 * <p>The inputs are what the vision sink sees: the time of each accepted fix and how far it landed
 * from the pose the drivetrain already had. A fix that agrees with the fused pose is the evidence;
 * a fix that disagrees says the pose was wrong a moment ago. Between fixes the pose runs on wheels
 * and the gyro and drifts, so the level decays with time since the last good fix.
 *
 * <p>Pure: no HAL, no NetworkTables. {@code Numbers} feeds it and publishes it.
 */
public final class LocalizationStatus {

  /** The levels, best first. */
  public enum Level {
    /** Good enough to score from: a fresh fix that agrees with the fused pose. */
    TRUSTED,
    /** Good enough to aim, feed and assist from. */
    HEALTHY,
    /** Wheels and gyro only, drifting. */
    DEGRADED,
    /** Do not believe the pose. */
    LOST;

    /** True for this level or a better one. */
    public boolean atLeast(Level other) {
      return ordinal() <= other.ordinal();
    }
  }

  /** The thresholds, all live-tunable from Numbers. */
  public static final class Config {
    /** A fix this recent, agreeing within {@link #trustedAgreementM}, makes the pose TRUSTED, s. */
    public double trustedFixAgeS = 0.5;
    /** How far a fix may land from the fused pose and still count as agreement for TRUSTED, m. */
    public double trustedAgreementM = 0.15;
    /**
     * After a slip or impact, a fix this close clears the disturbance, m. Wider than TRUSTED so a
     * camera a few centimetres off cannot hold the pose DEGRADED for a whole match, as on 2026-10-30.
     */
    public double recoveryAgreementM = 0.30;
    /** A fix this recent makes the pose HEALTHY, s. */
    public double healthyFixAgeS = 2.0;
    /** A fix landing further than this from the fused pose is not evidence of health, m. */
    public double healthyAgreementM = 0.5;
    /** How long a TRUSTED pose stays HEALTHY on wheels alone while nothing slips, s. */
    public double trustedCarryS = 3.0;
    /** Scoring may bridge a short loss of view after an agreeing fix, with no slip or impact, s. */
    public double scoringCarryS = 1.5;
    /** Maximum capture age for scoring on independently checked odometry, s. */
    public double odometryCarryS = 6.0;
    /** Cumulative travel since that fix, including a conservative allowance for camera latency, m. */
    public double odometryCarryDistanceM = 5.0;
    /** Physical upper speed bound for unseen travel during camera latency; Numbers supplies it. */
    public double maxPhysicalSpeedMps = Double.NaN;
    /** Physics Core's heuristic translation uncertainty ceiling; not calibrated shot accuracy, m. */
    public double odometryCarryStdDevM = 0.45;
    /** A fix this recent keeps the pose DEGRADED rather than LOST, s. */
    public double degradedFixAgeS = 8.0;
  }

  /** The field centre Limelight reports for a tag it sees but cannot place (WPILib blue origin), m. */
  public static final double UNPLACEABLE_X = 8.2705;

  public static final double UNPLACEABLE_Y = 4.0345;

  /** How close to the field centre a fix must land to be the unplaceable one, m. */
  static final double UNPLACEABLE_RADIUS_M = 0.05;

  private final Config config;
  private double lastFixTime = Double.NaN;
  private double lastFixDisagreementM = Double.NaN;
  private double lastTrustedTime = Double.NaN;
  private Level level = Level.LOST;
  private String why = "never seen a tag";
  private boolean scoringCarry;
  private double unsafeFixTime = Double.NEGATIVE_INFINITY;
  private double motionUnsafeTime = Double.NEGATIVE_INFINITY;
  private boolean needsPostDisturbanceFix;
  private double motionFixTime = Double.NaN;
  private double motionX = Double.NaN;
  private double motionY = Double.NaN;
  private double carryTravelM;

  public LocalizationStatus(Config config) {
    this.config = config;
  }

  public Config config() {
    return config;
  }

  /**
   * A fix was accepted and fused.
   *
   * @param time when the camera took it, s
   * @param disagreementM how far it landed from the pose the drivetrain had just before, m
   */
  public void recordFix(double time, double disagreementM) {
    if (!Double.isFinite(time)) {
      return;
    }
    if (Double.isNaN(lastFixTime) || time >= lastFixTime) {
      lastFixTime = time;
      lastFixDisagreementM = disagreementM;
    }
  }

  /**
   * Recomputes the level, once a loop.
   *
   * @param now the robot clock, s
   * @param visionOn false while vision is switched off in the pit (UseTagLimelights)
   * @param seeded whether vision has ever placed the robot
   * @param onField whether the fused pose is on the carpet
   * @param slipping whether a wheel is slipping (Physics Core), which makes wheel odometry drift fast
   * @return the new level
   */
  public Level update(double now, boolean visionOn, boolean seeded, boolean onField, boolean slipping) {
    return updateChecked(now, visionOn, seeded, onField, slipping, config.scoringCarryS, false);
  }

  /**
   * Production update: continue a confirmed absolute pose through a bounded loss of tags using
   * drivetrain odometry, with independent Physics Core health/uncertainty and disturbance checks.
   * A camera heartbeat, a predicted pose, or a physics update never refreshes the absolute-fix clock.
   */
  public Level update(double now, boolean visionOn, boolean seeded, boolean onField, boolean disturbed,
      double x, double y, double speedMps, boolean physicsHealthy, double translationStdDevM) {
    boolean motionFinite = Double.isFinite(x) && Double.isFinite(y)
        && Double.isFinite(speedMps) && speedMps >= 0.0;
    if (motionFinite) {
      if (lastFixTime != motionFixTime && Double.isFinite(lastFixTime)) {
        motionFixTime = lastFixTime;
        // A stopped robot may have braked after capture. Current speed cannot bound the unseen
        // travel: reserve the physical maximum for the complete latency interval instead.
        carryTravelM = config.maxPhysicalSpeedMps * Math.max(0.0, now - lastFixTime);
      } else if (Double.isFinite(motionX) && Double.isFinite(motionY)) {
        carryTravelM += Math.hypot(x - motionX, y - motionY);
      }
      motionX = x;
      motionY = y;
    }
    boolean checked = motionFinite && Double.isFinite(config.maxPhysicalSpeedMps)
        && config.maxPhysicalSpeedMps > 0.0 && physicsHealthy && Double.isFinite(translationStdDevM)
        && translationStdDevM >= 0.0 && translationStdDevM <= config.odometryCarryStdDevM
        && carryTravelM <= config.odometryCarryDistanceM;
    return updateChecked(now, visionOn, seeded, onField && motionFinite, disturbed,
        checked ? config.odometryCarryS : 0.0, checked);
  }

  /** A detected impact keeps pre-impact (including delayed) camera frames from repairing the pose. */
  public void recordDisturbance(double timestamp) {
    if (Double.isFinite(timestamp)) {
      unsafeFixTime = Math.max(unsafeFixTime, timestamp);
      if (timestamp > motionUnsafeTime) {
        motionUnsafeTime = timestamp;
        needsPostDisturbanceFix = true;
      }
    }
  }

  public double carryTravelMeters() {
    return carryTravelM;
  }

  private Level updateChecked(double now, boolean visionOn, boolean seeded, boolean onField,
      boolean slipping, double carryS, boolean checkedOdometry) {
    double age = Double.isNaN(lastFixTime) ? Double.POSITIVE_INFINITY : now - lastFixTime;
    double disagreement = Double.isNaN(lastFixDisagreementM) ? Double.POSITIVE_INFINITY : lastFixDisagreementM;
    if (Double.isFinite(lastFixTime) && (!visionOn || !seeded || !onField || slipping
        || disagreement > config.trustedAgreementM)) {
      // A collision/slip invalidates this anchor even after the motion has settled.
      // A queued solve captured before the impact must not repair a post-impact pose.
      unsafeFixTime = Math.max(unsafeFixTime, now);
    }
    if (Double.isFinite(lastFixTime) && (!visionOn || !seeded || !onField || slipping)) {
      recordDisturbance(now);
    }
    if (!slipping && visionOn && seeded && onField && age >= 0.0
        && lastFixTime > motionUnsafeTime && disagreement <= config.recoveryAgreementM) {
      needsPostDisturbanceFix = false;
    }

    if (!visionOn) {
      set(Level.LOST, "vision switched off");
    } else if (!seeded) {
      set(Level.LOST, "never seen a tag");
    } else if (!onField) {
      set(Level.LOST, "pose off the field");
    } else if (slipping || needsPostDisturbanceFix) {
      // FEED gates on healthy(), not trustworthy(): neither automatic pipeline may keep using
      // the pre-impact pose, even after motion settles. Explicit manual force remains separate.
      set(age <= config.degradedFixAgeS ? Level.DEGRADED : Level.LOST,
          "disturbance: waiting for a new agreeing fix");
    } else if (!slipping && lastFixTime > unsafeFixTime
        && age >= 0.0 && age <= config.trustedFixAgeS && disagreement <= config.trustedAgreementM) {
      set(Level.TRUSTED, "");
      lastTrustedTime = now;
    } else if (age >= 0.0 && age <= config.healthyFixAgeS && disagreement <= config.healthyAgreementM) {
      set(Level.HEALTHY, age > config.trustedFixAgeS
          ? String.format("no fix %.1f s", age)
          : String.format("fix %.2f m off", disagreement));
    } else if (checkedOdometry && !slipping && lastFixTime > unsafeFixTime
        && age >= 0.0 && age <= carryS && disagreement <= config.trustedAgreementM) {
      set(Level.HEALTHY, String.format("checked odometry %.1f s / %.1f m", age, carryTravelM));
    } else if (!slipping && lastFixTime > unsafeFixTime && !Double.isNaN(lastTrustedTime)
        && now - lastTrustedTime <= config.trustedCarryS) {
      set(Level.HEALTHY, String.format("on wheels %.1f s", now - lastTrustedTime));
    } else if (age <= config.degradedFixAgeS) {
      set(Level.DEGRADED, disagreement > config.healthyAgreementM && age <= config.healthyFixAgeS
          ? String.format("fix %.2f m off", disagreement)
          : String.format("no fix %.1f s", age));
    } else {
      set(Level.LOST, Double.isInfinite(age) ? "never seen a tag" : String.format("no fix %.0f s", age));
    }
    scoringCarry = level == Level.HEALTHY && !slipping && age >= 0.0
        && age <= carryS && disagreement <= config.trustedAgreementM
        && lastFixTime > unsafeFixTime;
    return level;
  }

  private void set(Level level, String why) {
    this.level = level;
    this.why = why;
  }

  public Level level() {
    return level;
  }

  /** Why the level is not TRUSTED, for the driver's screen; "" when it is. */
  public String why() {
    return why;
  }

  /** Seconds since the last accepted fix, infinite before the first. */
  public double secondsSinceFix(double now) {
    return Double.isNaN(lastFixTime) ? Double.POSITIVE_INFINITY : now - lastFixTime;
  }

  /** 581's isLocalizationHealthy(): good enough to aim and feed; false picks the FALLBACK pipelines. */
  public boolean healthy() {
    return level.atLeast(Level.HEALTHY);
  }

  /** 581's isTrustworthy(): good enough to score from. */
  public boolean trustworthy() {
    return level == Level.TRUSTED || scoringCarry;
  }

  /**
   * Whether a fix is the one a Limelight reports for a tag it sees and cannot place - a camera
   * missing the field map, or MegaTag2 with no heading: the field's centre, to the millimetre, with
   * a tag counted (Catalyst X1, four cameras at once, 2026-09-05). Catalyst rejects it on its legacy
   * reader only; this catches it on every path.
   */
  public static boolean isUnplaceable(double x, double y) {
    return Math.hypot(x - UNPLACEABLE_X, y - UNPLACEABLE_Y) <= UNPLACEABLE_RADIUS_M;
  }
}
