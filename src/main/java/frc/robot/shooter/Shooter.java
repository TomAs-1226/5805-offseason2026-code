package frc.robot.shooter;

import frc.lib.catalyst.hardware.MotorType;
import frc.lib.catalyst.mechanisms.FlywheelMechanism;
import frc.robot.Constants;
import org.wpilib.framework.RobotBase;
import org.wpilib.driverstation.RobotState;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.system.Timer;
import frc.lib.catalyst.logging.CatalystLog;
import com.ctre.phoenix6.configs.Slot0Configs;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.Executors;
import java.util.concurrent.ExecutorService;

/**
 * Four-motor, single-logical-flywheel shooter (top-left/right + bottom-left/right, mechanism bus).
 *
 * <p>Topology: CAN 33 (top-right) is the ONE leader — the only motor that runs a closed velocity
 * loop, carries real gains, and is read for {@link #atSpeed()}. The other three are Phoenix
 * Followers ganged on the leader's shaft (Catalyst {@code primaryFollower}s), set once at
 * construction and never re-commanded. (581's source carries a "// Top left motor is the leader"
 * comment; it is WRONG — top-right / CAN 33 leads. This port does not repeat it.)
 *
 * <p>Control is torque-current FOC on real hardware (Numbers' motors are Pro licensed): the
 * closed-loop gains are in AMPS and a live additive feedforward in amps is injected every loop to
 * fight the RPM sag when a ball hits the wheels. That requires {@code track(velocity,
 * feedforwardAmps)}, which throws unless {@code torqueCurrentFOC} is set, so it is set below — on
 * hardware. Phoenix's 2027 sim (as of alpha-6) never settles a torque-current FOC velocity request
 * at its setpoint under HAL simulation, so {@link RobotBase#isSimulation()} instead selects a plain
 * VelocityVoltage request with gains converted to volts ({@link ShooterConfig#SIM_KP_VOLTS} and
 * friends) — the one place this class's behavior forks between hardware and sim.
 *
 * <p>Manager pattern: this is a plain actuator, not a state machine. A single default command —
 * {@code flywheel.track(() -&gt; targetRps, () -&gt; ffAmps)} — is scheduled ONCE in the constructor
 * and re-reads {@link #targetRps} and {@link #ffAmps} every loop. That default command is the one
 * place this codebase uses a WPILib Command outside driver bindings; it is what lets the periodic
 * manager drive a command-based Catalyst mechanism cleanly. The manager owns the state machine, the
 * distance-&gt;RPM lookups, and the feedforward floor logic, and pushes results in through
 * {@link #setTarget(double)} / {@link #setFeedforwardAmps(double)} each loop.
 */
public class Shooter {

  private final FlywheelMechanism flywheel;
  private static final ExecutorService GAIN_WRITES = Executors.newSingleThreadExecutor(task -> {
    Thread thread = new Thread(task, "Numbers-shooter-gains");
    thread.setDaemon(true);
    return thread;
  });
  private final ShooterGainTuning gainTuning;

  /** Live velocity setpoint in RPS, re-read by the default command every loop. 0 = idle. */
  private double targetRps = 0.0;

  /** Live additive torque-current feedforward in AMPS, re-read by the default command every loop. */
  private double ffAmps = 0.0;

  /** Constructs the shooter flywheel and schedules its single tracking default command. */
  public Shooter() {
    // See the class javadoc and ShooterConfig's SIM_* constants: real hardware stays on
    // torque-current FOC, simulation falls back to a voltage-domain velocity loop.
    boolean sim = RobotBase.isSimulation();
    ShooterGainTuning.Gains requested = requestedGains();
    // Boot settings are loaded before construction; an already-enabled test/late construction
    // retains the inherited baseline and waits for disable before accepting changed gains.
    ShooterGainTuning.Gains startup = RobotState.isEnabled()
        ? new ShooterGainTuning.Gains(ShooterConfig.KP, ShooterConfig.KS, ShooterConfig.KV) : requested;
    ShooterGainTuning.Gains slotGains = sim ? startup.voltageSimulation() : startup;
    flywheel =
        new FlywheelMechanism(
            FlywheelMechanism.Config.builder()
                .name("Shooter")
                .canBus(Constants.SHOOTER_BUS)
                // CAN 33 top-right is the leader: CounterClockwise_Positive, i.e. NOT inverted.
                .motor(Constants.Mechanisms.SHOOTER_TOP_RIGHT)
                .primaryInverted(false)
                // Followers on the leader's shaft. oppose == MotorAlignmentValue.Opposed:
                //   top-left  (30): Opposed  -> runs Clockwise_Positive
                //   bottom-left (31): Opposed -> runs Clockwise_Positive
                //   bottom-right(32): Aligned -> runs CounterClockwise_Positive
                .primaryFollower(Constants.Mechanisms.SHOOTER_TOP_LEFT, true)
                .primaryFollower(Constants.Mechanisms.SHOOTER_BOTTOM_LEFT, true)
                .primaryFollower(Constants.Mechanisms.SHOOTER_BOTTOM_RIGHT, false)
                .motorType(MotorType.KRAKEN_X60)
                .gearRatio(1.0) // direct drive: SensorToMechanismRatio 1.0, motor RPM == wheel RPM
                .moi(ShooterConfig.FLYWHEEL_INERTIA_KG_M2) // drum rollers plus belt-reflected steel flywheel
                .currentLimit(ShooterConfig.SUPPLY_CURRENT_LIMIT)
                .statorCurrentLimit(ShooterConfig.STATOR_CURRENT_LIMIT)
                // Real motors are Pro licensed and stay on torque-current FOC. Phoenix's 2027 sim
                // (as of alpha-6) never settles a torque-current FOC velocity request at its
                // setpoint under HAL simulation — the wheel parks near target with atSpeed()
                // permanently false (see ShootSequenceSimTest's shooterRps=41.x, atSpeed=false
                // trace) — so simulation runs a plain VelocityVoltage request instead.
                .torqueCurrentFOC(!sim)
                .torqueCurrentLimits(
                    ShooterConfig.PEAK_FORWARD_TORQUE_CURRENT,
                    ShooterConfig.PEAK_REVERSE_TORQUE_CURRENT)
                // Catalyst tolerance is RPS; 581's tight PREPARE_SCORE tolerance is 50 RPM. The
                // manager applies the score/feed entry and loaded tolerances against getVelocityRps().
                .velocityTolerance(
                    // Hardware uses 581's verbatim tolerance. Simulation gets a wider one: even a
                    // clean voltage loop settles with some steady-state ripple against FlywheelSim.
                    // Sim verifies sequencing; the real tolerance is exercised on hardware.
                    sim ? 3.0 : ShooterConfig.RPM_TOLERANCE / 60.0)
                // Sim uses its own voltage-domain gains (ShooterConfig.SIM_KP_VOLTS and friends,
                // converted from the amp-domain gains below) since a VelocityVoltage request run
                // with amp-tuned numbers as if they were volts would be wildly wrong.
                .pid(slotGains.kp(), 0.0, 0.0)
                .feedforward(
                    slotGains.ks(), slotGains.kv())
                .build());

    // The single allowed default command: re-reads targetRps/ffAmps every loop and issues the
    // torque-current velocity request with the live amps feedforward. targetRps 0 == idle. In
    // simulation torqueCurrentFOC is false, and track(velocity, feedforwardAmps) THROWS unless
    // torqueCurrentFOC is set (an amps feedforward has no meaning in a voltage loop) — so
    // simulation schedules the plain track(velocity) overload instead and ffAmps goes unread
    // there. setFeedforwardAmps() below still updates the field; it only matters on hardware.
    flywheel.setDefaultCommand(
        sim ? flywheel.track(() -> targetRps) : flywheel.track(() -> targetRps, () -> ffAmps));
    gainTuning = new ShooterGainTuning(gains -> CompletableFuture.supplyAsync(() -> {
      // Re-check on the worker: an enable arriving while a request was queued cancels the write.
      if (RobotState.isEnabled()) return new ShooterGainTuning.Result(false, "Enable arrived before gain apply");
      ShooterGainTuning.Gains applied = sim ? gains.voltageSimulation() : gains;
      Slot0Configs slot = new Slot0Configs();
      slot.kP = applied.kp(); slot.kS = applied.ks(); slot.kV = applied.kv();
      // I/D/A/G remain zero, matching construction. No current limits or followers are changed.
      var status = flywheel.getPrimaryMotor().getTalonFX().getConfigurator().apply(slot, 0.05);
      return new ShooterGainTuning.Result(status.isOK(), status.isOK() ? "" : status.toString());
    }, GAIN_WRITES));
  }

  private static ShooterGainTuning.Gains requestedGains() {
    var nt = NetworkTableInstance.getDefault();
    nt.getEntry(ShooterGainTuning.KP_KEY).setDefaultDouble(ShooterConfig.KP);
    nt.getEntry(ShooterGainTuning.KS_KEY).setDefaultDouble(ShooterConfig.KS);
    nt.getEntry(ShooterGainTuning.KV_KEY).setDefaultDouble(ShooterConfig.KV);
    return ShooterGainTuning.Gains.safe(nt.getEntry(ShooterGainTuning.KP_KEY).getDouble(ShooterConfig.KP),
        nt.getEntry(ShooterGainTuning.KS_KEY).getDouble(ShooterConfig.KS),
        nt.getEntry(ShooterGainTuning.KV_KEY).getDouble(ShooterConfig.KV));
  }

  /** Observes requested settings without waiting for CAN replies in the control loop. */
  public void updateTuning() {
    gainTuning.update(requestedGains(), !RobotState.isEnabled(), Timer.getTimestamp());
    CatalystLog.log("Numbers/Shooter/Gains/Pending", gainTuning.pending());
    CatalystLog.log("Numbers/Shooter/Gains/AppliedKnown", gainTuning.applied() != null);
    CatalystLog.log("Numbers/Shooter/Gains/Error", gainTuning.error());
    CatalystLog.log("Numbers/Shooter/Gains/Attempts", (double) gainTuning.attempts());
    CatalystLog.log("Numbers/Shooter/Gains/Domain", RobotBase.isSimulation() ? "Voltage simulation" : "Torque current amps");
    var applied = gainTuning.applied();
    CatalystLog.log("Numbers/Shooter/Gains/AppliedKp", applied == null ? Double.NaN : applied.kp());
    CatalystLog.log("Numbers/Shooter/Gains/AppliedKs", applied == null ? Double.NaN : applied.ks());
    CatalystLog.log("Numbers/Shooter/Gains/AppliedKv", applied == null ? Double.NaN : applied.kv());
  }

  /**
   * Sets the flywheel velocity setpoint in rotations per second. The manager converts an RPM table
   * value at the boundary ({@code rpm / 60.0}). A value of 0 idles the wheel.
   *
   * @param rps target velocity in rotations per second
   */
  public void setTarget(double rps) {
    this.targetRps = rps;
  }

  /**
   * Sets the additive torque-current feedforward in amps. The manager computes this from the feeder
   * current table plus the SCORE/FEED initial floor and bounded shortfall recovery; the Shooter just applies it.
   *
   * @param amps additive feedforward current in amps
   */
  public void setFeedforwardAmps(double amps) {
    this.ffAmps = amps;
  }

  /**
   * Idles the shooter: zeroes both the velocity setpoint and the feedforward (581 forces feedforward
   * to 0 in IDLE — the only state that does). To reproduce 581's 750 RPM warm-idle instead of a full
   * stop, the manager calls {@code setTarget(ShooterConfig.IDLE_RPM / 60.0)} rather than this.
   */
  public void idle() {
    this.targetRps = 0.0;
    this.ffAmps = 0.0;
  }

  /**
   * Whether the flywheel is within its configured velocity tolerance of the setpoint. Returns false
   * when idling (setpoint 0), matching 581's IDLE atGoal. The manager typically evaluates its own
   * per-state tolerance ladder against {@link #getVelocityRps()} instead of relying on this.
   *
   * @return true if at speed within tolerance
   */
  public boolean atSpeed() {
    return flywheel.atSpeed();
  }

  /**
   * The leader flywheel's measured velocity in rotations per second.
   *
   * @return current velocity in RPS
   */
  public double getVelocityRps() {
    return flywheel.getVelocity();
  }

  /**
   * Scoring time of flight for a distance, used by aiming / shoot-on-the-move. Table lookup (both
   * 581 regression feature flags ship false).
   *
   * @param distanceMeters distance to the goal in meters
   * @return time of flight in seconds
   */
  public double getScoreTimeOfFlight(double distanceMeters) {
    return ShooterConfig.DISTANCE_TO_SCORE_TOF.get(distanceMeters);
  }

  /**
   * Feeding time of flight for a distance, used by aiming / shoot-on-the-move. Table lookup (both
   * 581 regression feature flags ship false).
   *
   * @param distanceMeters feeding distance in meters
   * @return time of flight in seconds
   */
  public double getFeedTimeOfFlight(double distanceMeters) {
    return ShooterConfig.DISTANCE_TO_FEED_TOF.get(distanceMeters);
  }

  /**
   * The underlying Catalyst flywheel, for wiring only (rumble bindings, telemetry, SysId). The
   * mechanism auto-registers with the CommandScheduler, so callers need not drive its periodic.
   *
   * @return the backing FlywheelMechanism
   */
  public FlywheelMechanism getMechanism() {
    return flywheel;
  }
}
