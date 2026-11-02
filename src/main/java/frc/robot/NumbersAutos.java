package frc.robot;

import frc.lib.catalyst.command.CatalystCommand;
import frc.lib.catalyst.command.Commands;
import frc.lib.catalyst.subsystems.swerve.SwerveSubsystem;
import frc.lib.catalyst.util.AutoSelector;
import frc.lib.catalyst.util.AllianceFlipUtil;
import frc.lib.catalyst.util.AutoStartCheck;
import frc.robot.autos.AutoRoutines;
import java.util.List;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Optional;
import java.util.function.Supplier;
import java.util.function.BooleanSupplier;
import org.wpilib.math.geometry.Pose2d;

/**
 * Numbers' autonomous routines, each on the dashboard chooser and as its own Driver Station op mode.
 *
 * <p><b>Do nothing</b> (the chooser's default - AutoSelector makes the first routine added the
 * default, so it is added first) keeps the drivetrain still. The offered placed-start autos are our
 * left/right deep sweeps, their one-pass fallbacks, center back-and-shoot and left/right trench disruptors.
 * They use our Java path follower; saved PathPlanner files are route previews. Each start pose
 * is watched by the auto start check.
 * A routine is added in three places - a method or {@link AutoRoutines.Routine} here, one line in the
 * constructor, one {@code @Autonomous} class in {@link Robot} - and a start pose in {@link #starts}
 * if it cares where it is put down.
 *
 * <p>Every routine reaches the drivetrain through {@link Numbers#autonomous}, which refuses to run
 * one while the drive guard says no.
 */
public final class NumbersAutos {

  /**
   * The routines with a start pose: two-pass sweeps, one-pass fallbacks and Disruptor. 581's four (Left and
   * Right normal and special) are not offered: ported as straight legs, each drives from its start in
   * the trench into the trench's inner wall. See Robot.
   */
  static final List<AutoRoutines.Routine> PLACED_ROUTINES = List.of(
      AutoRoutines.Routine.LEFT_DEEP,
      AutoRoutines.Routine.RIGHT_DEEP,
      AutoRoutines.Routine.LEFT_DEEP_ONE_PASS,
      AutoRoutines.Routine.RIGHT_DEEP_ONE_PASS,
      AutoRoutines.Routine.LEFT_TRENCH_PRELOAD,
      AutoRoutines.Routine.RIGHT_TRENCH_PRELOAD,
      AutoRoutines.Routine.RIGHT_BUMP_START,
      AutoRoutines.Routine.LEFT_DOLPHIN,
      AutoRoutines.Routine.RIGHT_DOLPHIN,
      AutoRoutines.Routine.LEFT_WIDE_DASH,
      AutoRoutines.Routine.RIGHT_WIDE_DASH,
      AutoRoutines.Routine.LEFT_DISRUPTOR,
      AutoRoutines.Routine.RIGHT_DISRUPTOR);

  /** Placed-start routines that must replace a leftover pose before moving. */
  private static final java.util.Set<String> SWEEPS = java.util.Set.of(
      AutoRoutines.Routine.LEFT_DEEP.label,
      AutoRoutines.Routine.RIGHT_DEEP.label,
      AutoRoutines.Routine.LEFT_DEEP_ONE_PASS.label,
      AutoRoutines.Routine.RIGHT_DEEP_ONE_PASS.label,
      AutoRoutines.Routine.LEFT_TRENCH_PRELOAD.label,
      AutoRoutines.Routine.RIGHT_TRENCH_PRELOAD.label,
      AutoRoutines.Routine.RIGHT_BUMP_START.label,
      AutoRoutines.Routine.LEFT_DOLPHIN.label,
      AutoRoutines.Routine.RIGHT_DOLPHIN.label,
      AutoRoutines.Routine.LEFT_WIDE_DASH.label,
      AutoRoutines.Routine.RIGHT_WIDE_DASH.label,
      AutoRoutines.Routine.LEFT_DISRUPTOR.label,
      AutoRoutines.Routine.RIGHT_DISRUPTOR.label);

  private final SwerveSubsystem drive;
  private final AutoRoutines.AutoContext context;
  private final BooleanSupplier freshCenterFix;
  static final String CENTER_AUTO_NAME = "Center back-and-shoot";
  private final AutoSelector selector = new AutoSelector();
  /** Where each routine expects the robot to be set down, blue origin. Only the ones that care. */
  private final Map<String, Pose2d> starts = new LinkedHashMap<>();

  NumbersAutos(SwerveSubsystem drive, AutoRoutines.AutoContext context) {
    this(drive, context, () -> false);
  }

  NumbersAutos(SwerveSubsystem drive, AutoRoutines.AutoContext context,
      BooleanSupplier freshCenterFix) {
    this.drive = drive;
    this.context = context;
    this.freshCenterFix = freshCenterFix;
    selector.addCustom("Do nothing", this::doNothing);
    selector.addCustom(CENTER_AUTO_NAME, this::centerBackAndShoot);
    starts.put(CENTER_AUTO_NAME, AutoRoutines.centerStart(false));
    for (AutoRoutines.Routine r : PLACED_ROUTINES) {
      selector.addCustom(r.label, () -> routine(r));
      starts.put(r.label, r.startBlue);
    }
  }

  /** A selected placed-start routine, fresh. */
  CatalystCommand routine(AutoRoutines.Routine r) {
    return r.build(context);
  }

  /** What the dashboard chooser currently points at. A fresh command each call. */
  CatalystCommand selected() {
    return selector.getSelected();
  }

  /** The chooser, for the Console mirror. */
  AutoSelector selector() {
    return selector;
  }

  /**
   * A start check that knows which routine is about to run: the op mode the Driver Station has
   * selected when it names one that cares, else the dashboard chooser.
   */
  AutoStartCheck startCheck(Supplier<Pose2d> currentPose) {
    // The starts are blue-origin, and so is the pose; on red the robot is set down at the mirror.
    return new AutoStartCheck(currentPose, () -> Optional.ofNullable(starts.get(currentAutoName()))
        .map(p -> context.red().getAsBoolean() ? AllianceFlipUtil.flip(p) : p));
  }

  /**
   * Where the routine an op mode runs expects the robot set down, on our alliance; empty for one that
   * does not care. "Selected on dashboard" means the chooser's routine.
   */
  Optional<Pose2d> startPoseFor(String opModeName) {
    String name = nameFor(opModeName);
    return Optional.ofNullable(starts.get(name))
        .map(p -> context.red().getAsBoolean() ? AllianceFlipUtil.flip(p) : p);
  }

  /**
   * Whether a placed-start routine must replace a pose left over from before the robot was set down.
   * Trench sweeps and disruptors need the selected starting mark. With the trench's tag in view the camera's pose is used; without
   * it, the routine's mark, and never a stale HEALTHY.
   */
  boolean startsBlind(String opModeName) {
    String name = nameFor(opModeName);
    return SWEEPS.contains(name) || CENTER_AUTO_NAME.equals(name);
  }

  /** A trench sweep or disruptor: placed on its mark, so the mark is the start on either side. */
  boolean startsInTrench(String opModeName) {
    return SWEEPS.contains(nameFor(opModeName));
  }

  /** The op mode that runs whatever the dashboard chooser points at (Robot.SelectedOnDashboard). */
  static final String CHOOSER_OP_MODE = "Selected on dashboard";

  /**
   * The routine an op mode runs: itself, or the chooser's for the one op mode that is the chooser.
   * An unknown or retired op mode never borrows the chooser's starting mark.
   */
  private String nameFor(String opModeName) {
    return CHOOSER_OP_MODE.equals(opModeName) ? selector.getSelectedName() : opModeName;
  }

  private String currentAutoName() {
    try {
      String fromDs = org.wpilib.driverstation.RobotState.getOpMode();
      if (fromDs != null && starts.containsKey(fromDs)) {
        return fromDs;
      }
    } catch (RuntimeException ignored) {
      // no Driver Station, as on a desktop
    }
    return selector.getSelectedName();
  }

  // ------------------------------------------------------------------ the routines

  /** Nothing. The hood and deploy still home, because every match start arms homing. */
  CatalystCommand doNothing() {
    return Commands.none().withName("Do nothing");
  }

  CatalystCommand centerBackAndShoot() {
    return AutoRoutines.centerBackAndShoot(context, freshCenterFix);
  }

}
