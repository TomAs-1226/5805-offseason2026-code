package frc.robot;

import frc.robot.ConsoleManifest.Tunable;
import java.util.ArrayList;
import java.util.List;

/**
 * Every live setting Numbers honours, by its NetworkTables key, and the manifest that tells Catalyst
 * Console about them ({@code /Catalyst/Tunables/.manifest}). Adapted from Catalyst X1's.
 *
 * <p>The keys are the ones {@link Numbers} opens its entries on, so the manifest and the code that
 * reads the values cannot name different topics. Nothing is declared that nothing reads. One live
 * setting is deliberately not declared: {@code Driver/Curve} is a string (LINEAR, QUADRATIC, CUBIC,
 * EXPO), and the Console only draws sliders and switches.
 *
 * <p>Shot/intake settings have an explicit file-backed allowlist. Shooter gains apply only disabled;
 * only bounded shooting/collection outputs are saved; setup requests and manual test outputs are not.
 */
final class NumbersTunables {
  private NumbersTunables() {}

  static final String DRIVER = "/Catalyst/Numbers/Driver/";
  static final String RUMBLE = "/Catalyst/Numbers/Rumble/";
  static final String SETUP = "/Catalyst/Numbers/Setup/";
  /** Robot disabled: measure the intake's and the hood's travel by hand (TravelSetup). */
  static final String MEASURE_TRAVEL = SETUP + "MeasureTravel";

  // ------------------------------------------------------------------ driver feel
  /** The translation sticks' deadband, through the DriverProfile; 0.02 by default. */
  static final String DEADBAND = DRIVER + "Deadband";
  /** The DriverProfile's cap on the translation sticks, a fraction of top speed. */
  static final String SPEED_CAP = DRIVER + "SpeedCap";
  /** Independent turn-stick centre-noise allowance; 0.02 by default. */
  static final String TURN_DEADBAND = DRIVER + "TurnDeadband";
  /** The driver preset: NEUTRAL, NEW_DRIVER or VETERAN (frc.robot.drive.DriverPreset). */
  static final String PROFILE = DRIVER + "Profile";
  /** The hardest launch and stop the shared control lets the sticks ask, m/s^2. */
  static final String ACCEL_LIMIT = DRIVER + "AccelLimitMps2";
  static final String DECEL_LIMIT = DRIVER + "DecelLimitMps2";
  /** Teleop only: track wheel velocity, or fall back to the established open-loop voltage mode. */
  static final String CLOSED_LOOP_VELOCITY = DRIVER + "ClosedLoopVelocity";
  /** The heading hold's gain, rad/s per radian. */
  static final String HOLD_KP = DRIVER + "HoldKp";
  /** Intake and face: how hard, and how fast at most, the robot swings to face the left stick. */
  static final String FACE_TRAVEL_KP = DRIVER + "FaceTravelKp";
  static final String FACE_TRAVEL_MAX_RATE = DRIVER + "FaceTravelMaxRateRadps";
  /** How long one tap of the unjam button unjams for, s. */
  static final String UNJAM_TAP = DRIVER + "UnjamTapSeconds";
  /** Intake and face: the point it turns the robot about, ahead of the centre, m. 0 is the centre. */
  static final String FACE_PIVOT_FORWARD = DRIVER + "FacePivotForwardM";
  /** Not declared - a string. See the class comment. */
  static final String CURVE = DRIVER + "Curve";

  // ------------------------------------------------------------------ rumble
  /** Scales every buzz, 0 to 1. */
  static final String RUMBLE_STRENGTH = RUMBLE + "Strength";

  /** Every event Numbers buzzes a pad for, each with its own on/off switch. */
  enum Rumble {
    SHOOTING("Shooting", "Buzz the driver when the robot starts shooting"),
    HOPPER_FULL("HopperFull", "Buzz the driver when the hopper reads full"),
    DRIVE_REFUSED("DriveRefused", "Buzz the driver when the drive guard holds the drivetrain"),
    BROWNOUT("Brownout", "Buzz the driver when a brownout is predicted"),
    TIP_RISK("TipRisk", "Buzz the driver when the tipping risk is high"),
    SAFETY_TRIP("SafetyTrip", "Buzz the driver when the safety watchdog trips");

    private final String leaf;
    private final String label;

    Rumble(String leaf, String label) {
      this.leaf = leaf;
      this.label = label;
    }

    String key() {
      return RUMBLE + leaf;
    }

    String label() {
      return label;
    }
  }

  // ------------------------------------------------------------------ bring-up
  /** Which CAN id the Find motor mode runs. */
  static final String FIND_MOTOR_ID = SETUP + "FindMotorId";

  // ------------------------------------------------------------------ aim (frc.robot.aiming)
  static final String AIM = "/Catalyst/Numbers/Aim/";
  /**
   * The facing request's heading gain, 1/s, which V8 also allocates the turn with. Catalyst X1's 6.0;
   * Numbers is far heavier, so it is the first thing to tune on the field.
   */
  static final String AIM_KP = AIM + "Kp";
  static final double AIM_KP_DEFAULT = 6.0;
  /** The largest turn rate the aim may command, rad/s. */
  static final String AIM_MAX_RATE = AIM + "MaxRateRadps";
  static final double AIM_MAX_RATE_DEFAULT = 3.5;
  /** Where the ball leaves, behind the centre, m: 0.286 by the CAD's hood pivot, 0 for 581's model. */
  static final String AIM_EXIT_BEHIND = AIM + "ExitBehindM";
  /** Whether the aim turns the robot while it scores or feeds; off, the driver turns it. */
  static final String AIM_TURNS = AIM + "Turns";

  /** 581's shot steadiness threshold: no shot while the averaged acceleration is above it, m/s². */
  static final String STEADY_THRESHOLD = "/Catalyst/Numbers/Shot/SteadyThresholdMps2";

  static final String SWEEP_SECONDS = "/Catalyst/Numbers/Hopper/ShuffleSecondsPerStroke";
  static final String SWEEP_INCHES = "/Catalyst/Numbers/Hopper/ShuffleInInches";
  static final String FUEL_ABOARD = "/Catalyst/Numbers/Hopper/FuelAboardBelowMeters";

  /** The tunable manifest's entries, in the order the Console lists them. */
  static List<Tunable> all() {
    List<Tunable> t = new ArrayList<>();

    String feel = "Driver feel";
    t.add(Tunable.number(DEADBAND, "Stick deadband", feel, 0.0, 0.3, 0.005, null));
    t.add(Tunable.number(TURN_DEADBAND, "Turn stick deadband", feel, 0.0, 0.4, 0.005, null));
    t.add(Tunable.number(ACCEL_LIMIT, "Launch limit", feel, 1.0, 30.0, 0.5, "m/s²"));
    t.add(Tunable.number(DECEL_LIMIT, "Stop limit", feel, 1.0, 30.0, 0.5, "m/s²"));
    t.add(Tunable.toggle(CLOSED_LOOP_VELOCITY, "Teleop closed-loop drive velocity", feel));
    t.add(Tunable.number(HOLD_KP, "Heading hold gain", feel, 0.0, 15.0, 0.25, null));
    t.add(Tunable.number(FACE_TRAVEL_KP, "Intake and face: heading gain", feel, 0.0, 15.0, 0.25, null));
    t.add(Tunable.number(FACE_TRAVEL_MAX_RATE, "Intake and face: turn-rate limit", feel, 0.5, 10.0, 0.25, "rad/s"));
    t.add(Tunable.number(UNJAM_TAP, "Unjam: how long one tap runs", feel, 0.2, 3.0, 0.1, "s"));
    t.add(Tunable.number(FACE_PIVOT_FORWARD, "Intake and face: pivot ahead of centre", feel, 0.0, 0.9, 0.01, "m"));
    t.add(Tunable.number(SPEED_CAP, "Speed cap (driving sticks)", feel, 0.2, 1.0, 0.05, null));

    String rumble = "Rumble";
    t.add(Tunable.number(RUMBLE_STRENGTH, "Strength", rumble, 0.0, 1.0, 0.05, null));
    for (Rumble r : Rumble.values()) {
      t.add(Tunable.toggle(r.key(), r.label(), rumble));
    }

    String bringUp = "Bring-up";
    t.add(Tunable.number(FIND_MOTOR_ID, "Find motor: CAN id to run (applies when the mode starts)",
        bringUp, 0, 62, 1, null));
    t.add(Tunable.toggle(MEASURE_TRAVEL, "Measure intake and hood travel by hand (robot disabled; "
        + "on, move both end to end, off)", bringUp));

    String aim = "Aim";
    t.add(Tunable.toggle(AIM_TURNS, "The aim turns the robot while scoring or feeding", aim));
    t.add(Tunable.number(AIM_KP, "Heading gain (1/s)", aim, 0.0, 15.0, 0.25, null));
    t.add(Tunable.number(AIM_MAX_RATE, "Turn-rate limit (rad/s)", aim, 0.5, 10.0, 0.25, null));
    // 2 mm steps, so the CAD's 0.286 m is a stop on the slider.
    t.add(Tunable.number(AIM_EXIT_BEHIND, "Ball exit behind the centre (m)", aim, 0.0, 0.5, 0.002, null));

    String shot = "Shot tuning (saved on disable)";
    t.add(Tunable.number(frc.robot.shooter.ShooterConfig.MANUAL_SCORE_RPM_KEY,
        "Manual score RPM (0 = baseline; temporary, ignored in auto)", "Practice shot tuning",
        0.0, frc.robot.shooter.ShooterConfig.MANUAL_SCORE_MAX_RPM, 25.0, "RPM"));
    t.add(Tunable.number(frc.robot.shooter.ShooterConfig.RPM_TRIM_KEY, "Shot RPM multiplier", shot,
        0.7, 1.4, 0.01, null));
    t.add(Tunable.number(frc.robot.shooter.ShooterConfig.SCORE_RPM_OFFSET_KEY,
        "Score RPM offset (after saved trims)", shot, -100.0, 100.0, 1.0, "RPM"));
    t.add(Tunable.number(frc.robot.shooter.ShooterConfig.HOOD_OFFSET_KEY, "Shot hood offset", shot,
        -5.0, 5.0, 0.1, "deg"));
    t.add(Tunable.number(frc.robot.shooter.ShooterConfig.NEAR_RPM_TRIM_KEY, "Near score RPM correction (1.42 m)", shot,
        0.7, 1.4, 0.01, null));
    t.add(Tunable.number(frc.robot.shooter.ShooterConfig.FAR_RPM_TRIM_KEY, "Far score RPM correction (4.92 m)", shot,
        0.7, 1.4, 0.01, null));
    t.add(Tunable.number(frc.robot.shooter.ShooterConfig.FEED_RPM_TRIM_KEY, "Shuttle RPM correction", shot,
        0.7, 1.6, 0.01, null));
    for (int i = 0; i < 4; i++) {
      t.add(Tunable.number(frc.robot.shooter.ShooterConfig.tunedDistanceKey(i),
          "Measured shot " + (i + 1) + ": center-to-hub range (0 = unused)", shot,
          0.0, 6.0, 0.0254, "m"));
      t.add(Tunable.number(frc.robot.shooter.ShooterConfig.tunedRpmKey(i),
          "Measured shot " + (i + 1) + ": base RPM", shot, 0.0, 3000.0, 25.0, "RPM"));
    }
    t.add(Tunable.number(frc.robot.shooter.ShooterGainTuning.KP_KEY, "Flywheel kP (applies disabled)", shot,
        0.0, 14.0, 0.25, "A/rps"));
    t.add(Tunable.number(frc.robot.shooter.ShooterGainTuning.KS_KEY, "Flywheel kS (applies disabled)", shot,
        0.0, 40.0, 0.1, "A"));
    t.add(Tunable.number(frc.robot.shooter.ShooterGainTuning.KV_KEY, "Flywheel kV (applies disabled)", shot,
        0.0, 1.0, 0.01, "A/rps"));
    String hopper = "Intake and hopper (saved on disable)";
    t.add(Tunable.number(frc.robot.conveyor.Conveyor.SHOOT_VOLTS_KEY, "Shooting floor voltage", hopper,
        frc.robot.conveyor.Conveyor.MIN_SHOOT_VOLTS, frc.robot.conveyor.Conveyor.MAX_SHOOT_VOLTS, 0.1, "V"));
    t.add(Tunable.number(frc.robot.feeder.Feeder.SHOOT_VOLTS_KEY, "Shooting indexer voltage", hopper,
        frc.robot.feeder.Feeder.MIN_SHOOT_VOLTS, frc.robot.feeder.Feeder.MAX_SHOOT_VOLTS, 0.1, "V"));
    t.add(Tunable.number(frc.robot.intake.Intake.COLLECTION_VOLTS_KEY, "Collection roller voltage", hopper,
        frc.robot.intake.Intake.MIN_COLLECTION_VOLTS, frc.robot.intake.Intake.MAX_COLLECTION_VOLTS, 0.1, "V"));
    t.add(Tunable.number(SWEEP_SECONDS, "Agitation reference sweep time", hopper, 0.0, 3.0, 0.05, "s"));
    t.add(Tunable.number(SWEEP_INCHES, "Fuel-safe inward endpoint", hopper, 7.0, 11.8, 0.1, "in"));
    t.add(Tunable.number(FUEL_ABOARD, "Fuel aboard below range", hopper, 0.0, 0.8, 0.01, "m"));
    return t;
  }

  /** The manifest as the Console reads it. */
  static String manifest() {
    return ConsoleManifest.tunables(all());
  }

  /**
   * A live number, made safe: the fallback when it is not a number at all, else clamped. Any
   * NetworkTables client can write any double to these topics, and a NaN deadband is a stick that
   * reads NaN.
   */
  static double knob(double value, double min, double max, double fallback) {
    return Double.isFinite(value) ? Math.clamp(value, min, max) : fallback;
  }

  /**
   * A rumble pattern's value at the live strength (see ScaledRumble): both clamped to 0-1, and full
   * strength when the setting is not a number.
   */
  static double rumble(double value, double strength) {
    double v = Double.isFinite(value) ? Math.clamp(value, 0.0, 1.0) : 0.0;
    return v * knob(strength, 0.0, 1.0, 1.0);
  }
}
