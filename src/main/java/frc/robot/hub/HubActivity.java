package frc.robot.hub;

import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.Alliance;
import org.wpilib.framework.RobotBase;
import org.wpilib.system.Timer;
import frc.lib.catalyst.logging.CatalystLog;
import frc.lib.catalyst.util.TunableNumber;
import frc.robot.config.DSOptions;
import java.util.Optional;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.MatchState;

/**
 * Tracks the 2026 hub shift schedule and answers "can I score right now?" for the rest of the robot.
 *
 * <p>Port of 581's {@code frc.robot.hub_activity.HubActivity}. 581 wore a
 * {@code StateMachineSubsystem} costume with a single meaningless state; that framework plumbing is
 * dropped. This is a plain manager: construct it once, call {@link #autonomousInit()} /
 * {@link #teleopInit()} from the matching {@code Robot} hooks, and call {@link #periodic()} every
 * loop from {@code Robot.robotPeriodic()}. The shift ladders themselves live in the pure, tested
 * {@link FmsUtil}; this class owns only the impure parts 581 kept inline: the two match timers, the
 * FMS game-specific-message read, and the driver-station option overrides.
 *
 * <p>All timestamps are seconds since MATCH START (auto start), not since teleop.
 */
public class HubActivity {
  // 581 source: HubActivity "HubActivity/FieldHubDelay" tunable, default 2.0 s — the ± half-width
  // of the TOF probe window. 581 used DogLog.tunable; this port uses Catalyst's TunableNumber, which
  // is the tuning primitive this repo already standardizes on (see Robot.java).
  private final TunableNumber fieldHubDelay = new TunableNumber("HubActivity/FieldHubDelay", 2.0);

  // 581 defect, kept deliberately: two free-running timers, both started in the constructor. The
  // auto timer is the raw match clock; the teleop path re-bases off the teleop timer plus the 23 s
  // MATCH_TIME_AT_TELEOP_START offset. USE_TELEOP_TIMER lets you fall back to the single auto clock
  // if the teleop re-base ever misbehaves.
  private final Timer teleopTimer = new Timer();
  private final Timer autoTimer = new Timer();

  private double timeSinceMatchStart = 0.0;
  private double timeUntilNextShift = 0.0;
  private boolean actualHubActive = true;
  private String currentShift = "";
  private boolean shouldBeastMode = false;

  /** 581's beast mode starts this long before the match ends, s (HubActivity: ENDGAME_DURATION - 5.0). */
  public static final double BEAST_MODE_BEFORE_END_S = 5.0;

  // Set true ONLY in autonomousInit() and NEVER reset. Once auto has run, disabling mid-match
  // (e-stop, field fault) must NOT rewind the clock; only a fresh boot / teleop-only practice does.
  private boolean hasStartedMatch = false;

  /** Creates the manager and starts both match timers running. */
  public HubActivity() {
    autoTimer.start();
    teleopTimer.start();
  }

  /**
   * Re-bases the match clock to 0 and latches that the match has started. Call from {@code
   * Robot.autonomousInit()}.
   */
  public void autonomousInit() {
    autoTimer.restart();
    hasStartedMatch = true;
    timeSinceMatchStart = FmsUtil.MATCH_TIME_AT_AUTO_START;
  }

  /**
   * Re-bases the teleop timer and sets the match clock to the 23 s teleop-start offset. Call from
   * {@code Robot.teleopInit()}.
   */
  public void teleopInit() {
    teleopTimer.restart();
    timeSinceMatchStart = FmsUtil.MATCH_TIME_AT_TELEOP_START;
  }

  /**
   * Samples the timers and FMS state, recomputes the derived hub booleans, and logs. Call every loop
   * from {@code Robot.robotPeriodic()}.
   */
  public void periodic() {
    // Timebase selection (581 collectInputs). Autonomous, disabled, or the teleop-timer opt-out all
    // read the raw auto clock; an enabled teleop match reads the re-based teleop clock.
    if (RobotState.isAutonomous()
        || RobotState.isDisabled()
        || !DSOptions.USE_TELEOP_TIMER.getAsBoolean()) {
      timeSinceMatchStart = autoTimer.get();
    } else if (RobotState.isEnabled()) {
      timeSinceMatchStart = teleopTimer.get() + FmsUtil.MATCH_TIME_AT_TELEOP_START;
    }

    timeUntilNextShift = FmsUtil.timeUntilNextShiftChange(timeSinceMatchStart, wonAutoOrDefault());
    actualHubActive = calculateActualHubActive();
    currentShift = calculateCurrentShift();
    shouldBeastMode =
        beastModeAt(
            RobotState.isTeleop(), DSOptions.USE_HUB_STATE.getAsBoolean(), timeSinceMatchStart);

    // Edge case (581 whileInState): while sitting disabled pre-match, pin both clocks at 0 every
    // loop. hasStartedMatch gates this off the instant auto begins, so a real match never rewinds.
    if (RobotState.isDisabled() && !hasStartedMatch) {
      teleopTimer.stop();
      teleopTimer.reset();
      autoTimer.stop();
      autoTimer.reset();
    }

    // Driver-facing telemetry. 581 used DogLog.forceNt (push to NT even with logging off); Catalyst's
    // default sink is NetworkTables, so plain CatalystLog.log lands in the same place.
    CatalystLog.log("HubActivity/CurrentShift", currentShift);
    CatalystLog.log("HubActivity/TimeUntilNextShift", timeUntilNextShift);
    CatalystLog.log("HubActivity/TimeSinceMatchStart", timeSinceMatchStart);
    CatalystLog.log("HubActivity/TimeSinceTeleopEnable", teleopTimer.get());
    CatalystLog.log("HubActivity/ActualHubActive", actualHubActive);
    CatalystLog.log("HubActivity/ShouldBeastMode", shouldBeastMode);
  }

  /**
   * Beast mode: the last {@value #BEAST_MODE_BEFORE_END_S} s of the match, when every ball left should go at once
   * (581's HubActivity). The scoring feed then skips its compaction wait and the power manager gives the feeder and
   * conveyor 30 A.
   */
  public boolean shouldBeastMode() {
    return shouldBeastMode;
  }

  /** 581's rule: teleop, the hub schedule in use, and the match clock past its end less five seconds. */
  static boolean beastModeAt(boolean teleop, boolean useHubState, double timeSinceMatchStart) {
    return teleop
        && useHubState
        && timeSinceMatchStart > FmsUtil.ENDGAME_DURATION - BEAST_MODE_BEFORE_END_S;
  }

  /**
   * Ground-truth hub state right now, for driver feedback (LED colour) and logging.
   *
   * <p>Unlike {@link #willBeActiveIn(double)} this has NO pit override — the LED must show the real
   * field state even on the bench. That asymmetry is 581's: pit mode forces the shot GATE open
   * without lying about the actual hub.
   *
   * @return true if the hub accepts scoring at this instant
   */
  public boolean isHubActive() {
    return actualHubActive;
  }

  /**
   * The shot gate: will the hub still be active when a ball fired now lands, {@code tofSeconds} from
   * now? This is what every SCORE transition should check, not {@link #isHubActive()}.
   *
   * <p>Mirrors 581 {@code getTOFBasedHubActive}: {@code PIT_FUNCTIONALITY} forces true (bench-test
   * bypass — must never be left on-field), and hub logic disabled or autonomous also forces true.
   * Otherwise it delegates to the permissive OR probe in {@link FmsUtil#isHubActiveWithTof}.
   *
   * @param tofSeconds the shot's time of flight (typically distance-dependent, pushed by the caller)
   * @return true if the shot should be permitted
   */
  public boolean willBeActiveIn(double tofSeconds) {
    if (DSOptions.PIT_FUNCTIONALITY.getAsBoolean()) {
      return true;
    }
    if (!DSOptions.USE_HUB_STATE.getAsBoolean() || RobotState.isAutonomous()) {
      return true;
    }
    return FmsUtil.isHubActiveWithTof(
        timeSinceMatchStart, tofSeconds, fieldHubDelay.get(), wonAutoOrDefault());
  }

  /**
   * The dashboard shift label ("TRANSITION"/"WON"/"LOST"/"SHIFT 1".."ENDGAME"), or "" when disabled
   * or not in teleop.
   *
   * @return the current shift label
   */
  public String getCurrentShift() {
    return currentShift;
  }

  /**
   * Seconds until the next hub state change, for the driver countdown.
   *
   * @return seconds until the next change
   */
  public double getTimeUntilNextShift() {
    return timeUntilNextShift;
  }

  // Mirrors 581 calculateActualHubActive: hub is always active in auto or with hub logic disabled.
  private boolean calculateActualHubActive() {
    if (!DSOptions.USE_HUB_STATE.getAsBoolean() || RobotState.isAutonomous()) {
      return true;
    }
    return FmsUtil.isHubActive(timeSinceMatchStart, wonAutoOrDefault());
  }

  // The DS-state guard 581 kept at the top of FmsUtil.currentShift, applied here so FmsUtil stays
  // pure. The label uses the RAW tri-state (empty -> "TRANSITION"), not the defaulted boolean.
  private String calculateCurrentShift() {
    if (RobotState.isDisabled() || !RobotState.isTeleop()) {
      return "";
    }
    return FmsUtil.currentShift(timeSinceMatchStart, resolveAutoWinner());
  }

  // Resolved winner for the activity/countdown ladders: FMS answer if any, else the DEFAULT_WON_AUTO
  // DS toggle. In simulation the FMS answer is always empty, so DEFAULT_WON_AUTO is the ONLY thing
  // driving hub behavior there.
  private boolean wonAutoOrDefault() {
    return resolveAutoWinner().orElse(DSOptions.DEFAULT_WON_AUTO.getAsBoolean());
  }

  // Port of 581 FmsUtil.isAutoWinner. Reads the FMS game-specific message: 'R' -> red won,
  // 'B' -> blue won, resolved against our own alliance. Empty in simulation or with no/other message.
  private Optional<Boolean> resolveAutoWinner() {
    if (RobotBase.isSimulation()) {
      return Optional.empty();
    }
    // The FMS game-specific message has no accessor in WPILib 2027 alpha-6. DriverStation is down
    // to four datalog methods, and nothing in org.wpilib.driverstation - RobotState, MatchState,
    // DriverStation - exposes it; searched every class in the installed alpha-6 jars.
    //
    // So this cannot be answered on 2027 yet, and says so by returning empty rather than guessing.
    // Every caller already treats empty as "unknown", because that is what simulation returned, so
    // the auto-winner rule simply does not fire instead of firing wrongly. Restore the block below
    // when WPILib brings the accessor back.
    //
    //   String gameData = DriverStation.getGameSpecificMessage();
    //   if (gameData.isEmpty()) {
    //     return Optional.empty();
    //   }
    //   return switch (gameData.charAt(0)) {
    //     case 'R' -> Optional.of(isRedAlliance());
    //     case 'B' -> Optional.of(!isRedAlliance());
    //     default -> Optional.empty();
    //   };
    return Optional.empty();
  }

  // Port of 581 FmsUtil.isRedAlliance: defaults to RED when the alliance is unknown.
  private boolean isRedAlliance() {
    return MatchState.getAlliance().orElse(Alliance.RED) == Alliance.RED;
  }
}
