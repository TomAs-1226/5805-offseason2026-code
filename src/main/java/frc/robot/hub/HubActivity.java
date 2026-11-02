package frc.robot.hub;

import org.wpilib.driverstation.Alliance;
import org.wpilib.framework.RobotBase;
import org.wpilib.system.Timer;
import frc.lib.catalyst.logging.CatalystLog;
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
  // 581 defect, kept deliberately: two free-running timers, both started in the constructor. The
  // auto timer is the raw match clock; the teleop path re-bases off the teleop timer plus the 23 s
  // MATCH_TIME_AT_TELEOP_START offset. USE_TELEOP_TIMER lets you fall back to the single auto clock
  // if the teleop re-base ever misbehaves.
  private final Timer teleopTimer = new Timer();
  private final Timer autoTimer = new Timer();
  private final HubMatchClock matchClock = new HubMatchClock();
  private final WinnerConsistency winnerConsistency = new WinnerConsistency();
  private boolean scheduleReliable;
  private boolean observedFmsThisMatch;
  private String scheduleReason = "NO VERIFIED SCHEDULE";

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

  /** Where the auto winner came from - see {@link #resolveWinner}. */
  public enum WinnerSource {
    /** The FMS game-specific message. */
    FMS,
    /** Simulation's DefaultWonAuto toggle: there is no FMS in simulation. */
    SIM_DEFAULT,
    /** Nobody knows. The hub gate stays open rather than guess (see resolveWinner). */
    UNKNOWN
  }

  /** Who won auto, and who said so. */
  public record Winner(Optional<Boolean> wonAuto, WinnerSource source) {}

  private Winner winner = new Winner(Optional.empty(), WinnerSource.UNKNOWN);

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
    matchClock.reset();
    winnerConsistency.reset();
    observedFmsThisMatch = false;
    hasStartedMatch = true;
    timeSinceMatchStart = FmsUtil.MATCH_TIME_AT_AUTO_START;
  }

  /**
   * Re-bases the teleop timer and sets the match clock to the 23 s teleop-start offset. Call from
   * {@code Robot.teleopInit()}.
   */
  public void teleopInit() {
    teleopTimer.restart();
    matchClock.reset();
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

    boolean fmsAttached = RobotState.isFMSAttached();
    boolean dsAttached = RobotState.isDSAttached();
    boolean simulation = RobotBase.isSimulation();
    if (fmsAttached) observedFmsThisMatch = true;
    Optional<Alliance> alliance = MatchState.getAlliance();
    timeSinceMatchStart = matchClock.update(timeSinceMatchStart, fmsAttached && dsAttached,
        RobotState.isEnabled(), RobotState.isAutonomous(), RobotState.isTeleop(), MatchState.getMatchTime());

    // A simulated FMS disconnect must fail open, not invent a replacement SIM_DEFAULT winner.
    boolean defaultSimulation = simulation && !observedFmsThisMatch;
    Winner candidate = resolveWinner(gameData(), alliance, fmsAttached, defaultSimulation,
        DSOptions.DEFAULT_WON_AUTO.getAsBoolean());
    // FMS defines game data as empty until AUTO assessment finishes; never latch an old result
    // carried through a new autonomous period as this match's winner.
    candidate = winnerForCurrentPeriod(candidate, dsAttached, RobotState.isTeleopEnabled(), timeSinceMatchStart);
    winner = winnerConsistency.accept(candidate, alliance);
    boolean simulatedSchedule = defaultSimulation && !fmsAttached
        && winner.source() == WinnerSource.SIM_DEFAULT && winner.wonAuto().isPresent();
    scheduleReliable = reliableSchedule(dsAttached, RobotState.isTeleopEnabled(), fmsAttached,
        defaultSimulation, alliance, winner, matchClock.synchronizedToFms(), winnerConsistency.contradicted());
    scheduleReason = scheduleReliable ? simulatedSchedule ? "SIMULATED SCHEDULE" : "VERIFIED FMS SCHEDULE"
        : !dsAttached ? "DS DISCONNECTED" : winnerConsistency.contradicted() ? "WINNER CONTRADICTION"
        : !fmsAttached && !defaultSimulation ? "NO FMS" : alliance.isEmpty() && !simulatedSchedule ? "ALLIANCE UNKNOWN"
        : winner.wonAuto().isEmpty() ? "WINNER UNKNOWN" : matchClock.reason();
    // A guessed schedule must not masquerade as a known driver countdown.
    timeUntilNextShift =
        scheduleReliable
            ? FmsUtil.timeUntilNextShiftChange(timeSinceMatchStart, winner.wonAuto().orElseThrow())
            : Double.NaN;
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
    CatalystLog.log("HubActivity/ClockSource", matchClock.synchronizedToFms() ? "FMS_SYNCED_LOCAL" : "LOCAL");
    CatalystLog.log("HubActivity/ScheduleReliable", scheduleReliable);
    CatalystLog.log("HubActivity/ScheduleReason", scheduleReason);
    CatalystLog.log("HubActivity/ClockReason", matchClock.reason());
    CatalystLog.log("HubActivity/CurrentShift", currentShift);
    CatalystLog.log("HubActivity/TimeUntilNextShift", timeUntilNextShift);
    CatalystLog.log("HubActivity/TimeSinceMatchStart", timeSinceMatchStart);
    CatalystLog.log("HubActivity/TimeSinceTeleopEnable", teleopTimer.get());
    CatalystLog.log("HubActivity/ActualHubActive", actualHubActive);
    CatalystLog.log("HubActivity/ShouldBeastMode", shouldBeastMode);
    CatalystLog.log("HubActivity/WinnerSource", winner.source().name());
    CatalystLog.log("HubActivity/WonAuto", winner.wonAuto().map(w -> w ? "WON" : "LOST").orElse("?"));
  }

  /** Who won auto and who said so, as of the last loop. */
  public Winner winner() {
    return winner;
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
   * Best-known hub state for driver feedback; unknown schedule is permissive and logged explicitly.
   *
   * <p>Unlike {@link #willBeActiveIn(double)} this has NO pit override — the LED must show the real
   * field estimate when known. ScheduleReliable distinguishes an unknown permissive state from a
   * verified field result; pit mode forces the shot GATE open separately.
   *
   * @return true if the hub accepts scoring at this instant
   */
  public boolean isHubActive() {
    return actualHubActive;
  }

  /**
   * The shot gate: will the hub still be active when a ball fired now lands, {@code tofSeconds} from
   * now? The caller includes feeder travel plus airborne time. This is what every normal SCORE
   * transition should check, not {@link #isHubActive()}.
   *
   * <p>Mirrors 581 {@code getTOFBasedHubActive}: {@code PIT_FUNCTIONALITY} forces true (bench-test
   * bypass — must never be left on-field), and hub logic disabled or autonomous also forces true.
   * Otherwise a reliable known schedule may wait for an active predicted arrival; missing or bad
   * timing inputs leave this veto open. The inherited ±2 s OR
   * window permitted feeding several seconds before activation and after the shift ended.
   *
   * @param tofSeconds total predicted arrival delay (feeder travel plus distance-dependent flight)
   * @return true if the shot should be permitted
   */
  public boolean willBeActiveIn(double tofSeconds) {
    if (DSOptions.PIT_FUNCTIONALITY.getAsBoolean() && !RobotState.isFMSAttached()) {
      return true;
    }
    if (!DSOptions.USE_HUB_STATE.getAsBoolean() || RobotState.isAutonomous()) {
      return true;
    }
    return arrivalIsActive(timeSinceMatchStart, tofSeconds, winner.wonAuto(), scheduleReliable);
  }

  /** Explicit scheduled-policy seam for arithmetic/manager tests. Production supplies trust separately. */
  public static boolean arrivalIsActive(
      double matchSeconds, double arrivalDelaySeconds, Optional<Boolean> wonAuto) {
    return arrivalIsActive(matchSeconds, arrivalDelaySeconds, wonAuto, true);
  }

  /** Timing is a veto only for a reliable known schedule; unavailable inputs never strand a shot. */
  public static boolean arrivalIsActive(double matchSeconds, double arrivalDelaySeconds,
      Optional<Boolean> wonAuto, boolean reliableSchedule) {
    if (!reliableSchedule || wonAuto.isEmpty()) return true;
    if (!Double.isFinite(matchSeconds) || matchSeconds < 0.0
        || !Double.isFinite(arrivalDelaySeconds) || arrivalDelaySeconds < 0.0
        || arrivalDelaySeconds > 5.0) return true;
    double arrival = matchSeconds + arrivalDelaySeconds;
    if (arrival >= FmsUtil.ENDGAME_DURATION) return false;
    return FmsUtil.isHubActive(arrival, wonAuto.orElseThrow());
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
    return !scheduleReliable || FmsUtil.isHubActive(timeSinceMatchStart, winner.wonAuto().orElseThrow());
  }

  // The DS-state guard 581 kept at the top of FmsUtil.currentShift, applied here so FmsUtil stays
  // pure. The label uses the RAW tri-state (empty -> "TRANSITION"), not the defaulted boolean.
  private String calculateCurrentShift() {
    if (RobotState.isDisabled() || !RobotState.isTeleop()) {
      return "";
    }
    return scheduleReliable ? FmsUtil.currentShift(timeSinceMatchStart, winner.wonAuto()) : "UNKNOWN";
  }

  /**
   * Who won auto: the FMS game-specific message ('R' red won, 'B' blue won, as 581's
   * FmsUtil.isAutoWinner reads it), or - in simulation only, where there is no FMS - the
   * DefaultWonAuto toggle. Otherwise unknown. There was a won/lost button for a person to answer
   * with; it went with the second pad (2026-10-04), since unknown already keeps the gate open.
   *
   * <p>Unknown is deliberately not a guess. The old code fell back to DefaultWonAuto (true) on the
   * robot too, and it could never read the message, so after a lost auto the gate refused shots in
   * every shift our hub was active and allowed them in every shift it was not. With the winner
   * unknown the hub gate stays open: a wasted ball in an inactive shift costs less than a full
   * hopper held through an active one.
   */
  static Winner resolveWinner(Optional<String> gameData, boolean red,
      boolean simulation, boolean simDefaultWonAuto) {
    return resolveWinner(gameData, Optional.of(red ? Alliance.RED : Alliance.BLUE),
        !simulation, simulation, simDefaultWonAuto);
  }

  static Winner resolveWinner(Optional<String> gameData, Optional<Alliance> alliance,
      boolean fmsAttached, boolean simulation, boolean simDefaultWonAuto) {
    if (simulation && !fmsAttached) {
      return new Winner(Optional.of(simDefaultWonAuto), WinnerSource.SIM_DEFAULT);
    }
    if (!fmsAttached || alliance.isEmpty()) return unknownWinner();
    String data = gameData.orElse("").trim();
    if (!(data.equalsIgnoreCase("R") || data.equalsIgnoreCase("B"))) return unknownWinner();
    boolean redWon = data.equalsIgnoreCase("R");
    return new Winner(Optional.of(redWon == (alliance.orElseThrow() == Alliance.RED)), WinnerSource.FMS);
  }

  static Winner winnerForCurrentPeriod(Winner candidate, boolean dsAttached,
      boolean teleopEnabled, double matchSeconds) {
    if (candidate.source() == WinnerSource.FMS && (!dsAttached || !teleopEnabled
        || !Double.isFinite(matchSeconds) || matchSeconds < FmsUtil.MATCH_TIME_AT_TELEOP_START))
      return unknownWinner();
    return candidate;
  }

  static boolean reliableSchedule(boolean dsAttached, boolean teleopEnabled, boolean fmsAttached,
      boolean simulation, Optional<Alliance> alliance, Winner winner, boolean freshClock,
      boolean winnerContradicted) {
    if (!dsAttached || !teleopEnabled || winnerContradicted || winner.wonAuto().isEmpty()) return false;
    if (simulation && !fmsAttached && winner.source() == WinnerSource.SIM_DEFAULT) return true;
    return fmsAttached && alliance.isPresent() && winner.source() == WinnerSource.FMS && freshClock;
  }

  private static Winner unknownWinner() { return new Winner(Optional.empty(), WinnerSource.UNKNOWN); }

  /** A contradictory winner/alliance cannot become a new authoritative schedule within one match. */
  static final class WinnerConsistency {
    private Optional<Boolean> firstWinner = Optional.empty();
    private Optional<Alliance> firstAlliance = Optional.empty();
    private boolean contradicted;
    void reset() { firstWinner = Optional.empty(); firstAlliance = Optional.empty(); contradicted = false; }
    boolean contradicted() { return contradicted; }
    Winner accept(Winner candidate, Optional<Alliance> alliance) {
      if (contradicted) return unknownWinner();
      if (candidate.source() != WinnerSource.FMS || candidate.wonAuto().isEmpty()) return candidate;
      if (firstWinner.isPresent() && (!firstWinner.equals(candidate.wonAuto()) || !firstAlliance.equals(alliance))) {
        contradicted = true;
        return unknownWinner();
      }
      firstWinner = candidate.wonAuto();
      firstAlliance = alliance;
      return candidate;
    }
  }

  /**
   * The FMS game-specific message. WPILib 2027 alpha-6 has it as {@code MatchState.getGameData()}
   * (backed by {@code DriverStationJNI.getGameData}); an earlier note here said alpha-6 had no
   * accessor, which was wrong - it had moved from DriverStation to MatchState.
   */
  private static Optional<String> gameData() {
    try {
      return MatchState.getGameData();
    } catch (RuntimeException e) {
      return Optional.empty();
    }
  }

}
