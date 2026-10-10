package frc.robot;

import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import frc.lib.catalyst.command.CatalystCommand;
import frc.lib.catalyst.command.Commands;
import frc.lib.catalyst.hardware.CatalystCANBus;
import frc.lib.catalyst.logging.CatalystLog;
import frc.lib.catalyst.util.AlertManager;
import frc.robot.Constants.CanDevice;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.system.Timer;

/**
 * The Find motor mode: which physical motor is CAN id N, and which way does it turn? The check behind
 * every id in the wiring plan, ported from Catalyst X1's {@code identifyMotor}.
 *
 * <p>It runs the motor at {@value #VOLTS} V for {@value #SECONDS} s and watches the four CANcoders. A
 * steer motor turns its module, so the CANcoder that moves names it; a drive motor moves no
 * CANcoder, so then it is whichever wheel spun. A mechanism motor is checked against what the plan
 * says positive output should do ({@link CanDevice#positive()}). The verdict goes to the console,
 * the Driver Station alerts and {@code /Catalyst/Numbers/FindMotor/}.
 *
 * <p>It drives the device through the object that already owns it - the drivetrain's module motor,
 * the mechanism's own Talon - so there is one last request per device, and it is this one. Two
 * things it will not do: run either deploy motor alone (the two sides of the deploy are one
 * mechanism, and one side driven alone racks it - the Home deploy mode drives both), and keep a
 * follower following: a follower that has been run alone stays in neutral until the robot code
 * restarts, which the verdict says.
 */
final class MotorFinder {
  static final double VOLTS = 1.5;
  static final double SECONDS = 1.0;
  /** Let the last status frames arrive before reading. */
  static final double SETTLE_S = 0.25;
  /** Below this a CANcoder only jittered, degrees. */
  static final double ENCODER_MOVED_DEG = 3.0;
  /** Below this a rotor did not turn, rotations. */
  static final double ROTOR_MOVED_TURNS = 0.05;

  private static final String NT = "Numbers/FindMotor/";

  private final SwerveDrivetrain<TalonFX, TalonFX, CANcoder> drivetrain;
  /** "bus/id" to the Talon object that already drives that device. */
  private final Map<String, TalonFX> owned = new HashMap<>();
  /** Talons made here for ids nothing owns, one per device however often the mode runs. */
  private final Map<String, TalonFX> probes = new HashMap<>();
  private TalonFX running;

  MotorFinder(SwerveDrivetrain<TalonFX, TalonFX, CANcoder> drivetrain, List<TalonFX> talons) {
    this.drivetrain = drivetrain;
    for (TalonFX t : talons) {
      owned.put(key(t.getNetwork().getName(), t.getDeviceID()), t);
    }
  }

  private static String key(String bus, int id) {
    return CatalystCANBus.of(bus).name() + "/" + id;
  }

  /** The command: find motor {@code id}. Requires what would otherwise command it. */
  CatalystCommand command(int id, Mechanism... requirements) {
    return Commands.of("Find motor " + id, coroutine -> find(id, coroutine), requirements)
        .finallyDo(() -> {
          // However it ends - finished, cancelled, disabled - the motor is left in neutral, not at the
          // last voltage, which Phoenix would otherwise keep applying.
          if (running != null) {
            running.setControl(new NeutralOut());
            running = null;
          }
        });
  }

  private void find(int id, Coroutine coroutine) {
    CanDevice planned = planned(id, Constants.canPlan());
    String refusal = refusal(id, planned);
    if (refusal != null) {
      report(id, refusal);
      return;
    }

    // Which bus: the plan's, or - for an id the plan does not have - whichever answers.
    List<String> buses = planned != null
        ? List.of(planned.bus())
        : Constants.allBuses();
    TalonFX motor = null;
    String bus = buses.get(0);
    for (String b : buses) {
      TalonFX candidate = owned.get(key(b, id));
      if (candidate == null) {
        candidate = probes.computeIfAbsent(key(b, id), k -> new TalonFX(id, Constants.phoenixBus(b)));
      }
      wait(coroutine, 0.5, candidate::isConnected);
      motor = candidate;
      bus = b;
      if (candidate.isConnected()) {
        break;
      }
    }
    if (motor == null || !motor.isConnected()) {
      report(id, verdict(id, planned, bus, false, 0, new double[4], NumbersDrivetrain.MODULE_NAMES));
      return;
    }

    double[] before = encoderDegrees();
    // The ROTOR: a steer motor on fused CANcoder feedback reports the CANcoder as its position.
    double rotorBefore = motor.getRotorPosition().refresh().getValueAsDouble();
    running = motor;
    VoltageOut out = new VoltageOut(VOLTS);
    double start = Timer.getTimestamp();
    while (Timer.getTimestamp() - start < SECONDS) {
      motor.setControl(out);
      coroutine.yield();
    }
    motor.setControl(new NeutralOut());
    running = null;
    wait(coroutine, SETTLE_S, () -> false);

    double rotorTurns = motor.getRotorPosition().refresh().getValueAsDouble() - rotorBefore;
    double[] after = encoderDegrees();
    double[] moved = new double[4];
    for (int i = 0; i < 4; i++) {
      moved[i] = ((after[i] - before[i]) % 360 + 540) % 360 - 180; // shortest way round
    }
    report(id, verdict(id, planned, bus, true, rotorTurns, moved, NumbersDrivetrain.MODULE_NAMES));
  }

  private static void wait(Coroutine coroutine, double seconds, java.util.function.BooleanSupplier done) {
    double start = Timer.getTimestamp();
    while (Timer.getTimestamp() - start < seconds && !done.getAsBoolean()) {
      coroutine.yield();
    }
  }

  private double[] encoderDegrees() {
    double[] deg = new double[4];
    for (int i = 0; i < 4; i++) {
      deg[i] = drivetrain.getModule(i).getEncoder().getAbsolutePosition().refresh().getValueAsDouble() * 360.0;
    }
    return deg;
  }

  private static void report(int id, String verdict) {
    System.out.println("[Numbers] " + verdict);
    CatalystLog.log(NT + "Id", (long) id);
    CatalystLog.log(NT + "Verdict", verdict);
    AlertManager.getInstance().info("Numbers", verdict);
  }

  // ------------------------------------------------------------------ the decisions, pure

  /** The plan's device with this id that is a Talon FX, else the first device with it, else null. */
  static CanDevice planned(int id, List<CanDevice> plan) {
    CanDevice any = null;
    for (CanDevice d : plan) {
      if (d.id() == id) {
        if (d.type().equals("TalonFX")) {
          return d;
        }
        any = any == null ? d : any;
      }
    }
    return any;
  }

  /** Why this id must not be run at all, or null when it may. */
  static String refusal(int id, CanDevice planned) {
    if (id < 0 || id > 62) {
      return "Find motor: " + id + " is not a CAN id (0 to 62). Set Setup/FindMotorId.";
    }
    if (planned == null) {
      return null;
    }
    if (!planned.type().equals("TalonFX")) {
      return "Find motor: id " + id + " is the " + planned.name() + " (" + planned.type()
          + ") in the plan, not a motor. Blink it from Tuner X instead.";
    }
    if (frc.robot.intake.Intake.RIGHT_ONLY && planned.name().equals("IntakeLeft")) {
      return "Find motor: left intake CAN 50 is isolated because its pulley is damaged; test right CAN 31 instead.";
    }
    if (planned.name().startsWith("Deploy")) {
      return "Find motor: id " + id + " is the " + planned.name() + ". The deploy's two motors are one"
          + " mechanism and one side run alone racks it: check them together with the Home deploy mode.";
    }
    return null;
  }

  /**
   * What one run showed.
   *
   * @param moved each module's CANcoder change, degrees, in {@code modules} order
   */
  static String verdict(int id, CanDevice planned, String bus, boolean connected, double rotorTurns,
      double[] moved, String[] modules) {
    String plan = planned == null ? "not in the CAN plan" : "plan: " + planned.name();
    if (!connected) {
      return "id " + id + " did not answer on " + bus + " (" + plan + "). Not wired, a different id, or"
          + " unpowered - check the breaker and Tuner X's device list.";
    }
    if (Math.abs(rotorTurns) < ROTOR_MOVED_TURNS) {
      return "id " + id + " answered on " + bus + " (" + plan + ") but its rotor did not turn - is the"
          + " robot enabled, and the motor's breaker in?";
    }
    List<String> turned = new ArrayList<>();
    String steerOf = null;
    double biggest = ENCODER_MOVED_DEG;
    for (int i = 0; i < modules.length; i++) {
      if (Math.abs(moved[i]) > ENCODER_MOVED_DEG) {
        turned.add(String.format("%s %+.1f deg", modules[i], moved[i]));
      }
      if (Math.abs(moved[i]) > biggest) {
        biggest = Math.abs(moved[i]);
        steerOf = modules[i];
      }
    }
    String spun = String.format("rotor %+.2f turns at +%.1f V", rotorTurns, VOLTS);
    if (steerOf != null) {
      String saw = "id " + id + " turned the " + steerOf + " module (" + String.join(", ", turned) + "; "
          + spun + "): it is that module's STEER motor";
      if (planned == null) {
        return saw + ". It is not in the CAN plan.";
      }
      return planned.name().equals(steerOf + "Steer")
          ? saw + " - matches the plan."
          : saw + " - MISMATCH: the plan says " + planned.name() + ". Fix the id or the plan.";
    }
    if (planned == null) {
      return "id " + id + " is not in the CAN plan; it spun (" + spun + ") and no module turned.";
    }
    if (planned.name().endsWith("Steer")) {
      return "id " + id + " spun (" + spun + ") but no module turned - MISMATCH: the plan says it is the "
          + planned.name() + ". Is it a drive motor, or is that module's CANcoder on another id?";
    }
    if (!planned.leader().isEmpty()) {
      return "id " + id + " (" + planned.name() + ", a follower of " + planned.leader() + ") spun: " + spun
          + ". Running alone, its direction means nothing, and it has stopped following - restart the"
          + " robot code before running that mechanism.";
    }
    if (planned.name().endsWith("Drive")) {
      return "id " + id + " (" + planned.name() + ") spun and no module turned (" + spun + "): a drive"
          + " motor. Check it was the " + planned.name().replace("Drive", "") + " wheel; the Wheel"
          + " directions mode checks which way.";
    }
    return "id " + id + " (" + planned.name() + ") spun: " + spun + ". Check that " + planned.positive()
        + " - if it went the other way, the inversion in its mechanism's config is wrong.";
  }
}
