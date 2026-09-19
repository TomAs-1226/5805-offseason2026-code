package frc.robot;

import frc.lib.catalyst.command.CatalystCommand;
import frc.lib.catalyst.command.Commands;
import frc.lib.catalyst.subsystems.swerve.SwerveSubsystem;
import frc.lib.catalyst.util.AutoSelector;
import frc.lib.catalyst.util.AutoStartCheck;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Optional;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;

/**
 * Numbers' autonomous routines, each on the dashboard chooser and as its own Driver Station op mode.
 *
 * <p>Two for now, both safe on any field: <b>Do nothing</b> (the chooser's default - AutoSelector
 * makes the first routine added the default, so it is added first) and <b>Leave</b>. 581's
 * three-cycle bump-crossing autos are the follow-up's: they need vision, the aiming solve and a path
 * follower (docs/PORT_SPEC.md, Trailblazer). A routine is added in three places - a method here, one
 * line in the constructor, one {@code @Autonomous} class in {@link Robot} - and a start pose in
 * {@link #starts} if it cares where it is put down, which the auto start check then watches.
 *
 * <p>Every routine reaches the drivetrain through {@link Numbers#autonomous}, which refuses to run
 * one while the drive guard says no.
 */
public final class NumbersAutos {

  private final SwerveSubsystem drive;
  private final AutoSelector selector = new AutoSelector();
  /** Where each routine expects the robot to be set down, blue origin. Only the ones that care. */
  private final Map<String, Pose2d> starts = new LinkedHashMap<>();

  NumbersAutos(SwerveSubsystem drive) {
    this.drive = drive;
    selector.addCustom("Do nothing", this::doNothing);
    selector.addCustom("Leave", this::leave);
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
    return new AutoStartCheck(currentPose, () -> Optional.ofNullable(starts.get(currentAutoName())));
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

  /**
   * Straight out 1.5 m along the way the robot faces, then X-brake. Relative to wherever it is set
   * down, so it needs no field position.
   */
  CatalystCommand leave() {
    Pose2d[] target = new Pose2d[1];
    return Commands.sequence(
            Commands.runOnce(() -> target[0] = drive.getPose().plus(new Transform2d(1.5, 0.0, Rotation2d.kZero))),
            drive.driveToPose(() -> target[0], 3.0, 0.05).withTimeout(5.0),
            drive.xBrake().withTimeout(0.5))
        .withName("Leave");
  }
}
