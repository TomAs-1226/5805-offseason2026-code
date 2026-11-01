package frc.robot.autos;

import org.wpilib.math.geometry.Pose2d;

/**
 * One step of an auto routine, as plain data - no {@code SwerveSubsystem}, no {@code RobotManager}, no
 * command. {@link AutoRoutines} builds each routine as a {@code List<RoutineStep>} first and only turns
 * that into a {@code CatalystCommand} afterward, so the step list (the points and their order, and which
 * request goes with which point) can be unit-tested without a robot.
 *
 * <p>Every {@link DriveTo#blueTarget()} is authored in the blue-alliance frame, same as
 * {@code AllianceFlipUtil}'s own convention; {@link AutoRoutines} mirrors it for Red at build time.
 */
public sealed interface RoutineStep {

    /** Drive to {@code blueTarget} (blue frame) with {@code SwerveSubsystem.driveToPose}. */
    record DriveTo(String label, Pose2d blueTarget, double timeoutSeconds) implements RoutineStep {}

    /** Crossing policy is explicit; trench and other paths retain the original tuck/heading gates. */
    enum BumpMode { SQUARE_TUCKED, DEPLOYED }

    /**
     * Drive through {@code bluePoints} (blue frame) without stopping at each one, with {@link PathFollower}:
     * the first point is where the leg starts, and the heading turns along it as the points say.
     *
     * <p>{@code request}, if there is one, is issued once as the robot passes point {@code
     * requestAtPoint} without slowing for it: the intake comes out as the robot clears the trench.
     *
     * <p>From the point {@code shootFromPoint} on (-1: never) the path is driven while RobotManager
     * shoots: the path gives the way over the field and the aim, not the path, turns the robot.
     */
    record DrivePath(String label, java.util.List<PathPoint> bluePoints, double timeoutSeconds,
            int requestAtPoint, RobotRequest request, int shootFromPoint, BumpMode bumpMode) implements RoutineStep {

        public DrivePath(String label, java.util.List<PathPoint> bluePoints, double timeoutSeconds,
                int requestAtPoint, RobotRequest request, int shootFromPoint) {
            this(label, bluePoints, timeoutSeconds, requestAtPoint, request, shootFromPoint, BumpMode.SQUARE_TUCKED);
        }

        /** Open bump travel: retain authored yaw, without waiting to face the ramp or retract. */
        public DrivePath withDeployedBump() {
            return new DrivePath(label, bluePoints, timeoutSeconds, requestAtPoint, request,
                    shootFromPoint, BumpMode.DEPLOYED);
        }

        /** A path that asks for nothing on the way. */
        public DrivePath(String label, java.util.List<PathPoint> bluePoints, double timeoutSeconds) {
            this(label, bluePoints, timeoutSeconds, -1, null, -1);
        }

        /** A path with a request on the way, and no shooting. */
        public DrivePath(String label, java.util.List<PathPoint> bluePoints, double timeoutSeconds,
                int requestAtPoint, RobotRequest request) {
            this(label, bluePoints, timeoutSeconds, requestAtPoint, request, -1);
        }
    }

    /**
     * One of two paths, chosen as the step starts: {@code whenPoseIsFresh} if a camera has placed the
     * robot in the last few seconds, {@code otherwise} if not. The first may thread somewhere narrow;
     * the second is the way to the same place that forgives a pose that has drifted.
     */
    record DrivePathEither(DrivePath whenPoseIsFresh, DrivePath otherwise) implements RoutineStep {}

    /**
     * Do {@code steps} only if the routine has been running for less than {@code beforeSeconds} when it
     * gets here; otherwise skip them all. A routine thrown off its timing does the part it has time
     * for, instead of starting something the end of auto will cut in half out on the field.
     */
    record OnlyIfBefore(double beforeSeconds, java.util.List<RoutineStep> steps) implements RoutineStep {}

    /** Issue one of RobotManager's public requests (see {@link RobotRequest}); fires once, does not block. */
    record Request(RobotRequest request) implements RoutineStep {}

    /** Hold position (whatever was last commanded) for a fixed duration. */
    record WaitSeconds(double seconds) implements RoutineStep {}

    /**
     * Stay put and let the aim turn the robot onto the shot, for at least {@code minSeconds} and then until the
     * hopper has stopped shooting, or {@code maxSeconds} at most (581's SHOOT_n: {@code (timeout(2.0) &&
     * !isShooting()) || timeout(3.25)}). 581's swerve aims whenever RobotManager scores, in auto too, and the heading
     * a leg arrives with is the path's, not the shot's (581's LEFT_SHOOT arrives about 40 degrees off the hub):
     * without the aim the heading gate never opens.
     */
    record AimedShot(double minSeconds, double maxSeconds, boolean useRemainingAutoTime) implements RoutineStep {
        public AimedShot(double minSeconds, double maxSeconds) {
            this(minSeconds, maxSeconds, false);
        }
    }

    /**
     * One of two aimed shots, chosen as the step starts: {@code whenPoseIsFresh} if a camera has placed
     * the robot in the last few seconds, {@code otherwise} if not. Without a pose RobotManager shoots
     * only standing still, so a shot that was to finish off one made on the move has to be the whole
     * shot instead.
     */
    record AimedShotEither(AimedShot whenPoseIsFresh, AimedShot otherwise) implements RoutineStep {}

    /** Ask the power manager for {@code state}, as 581's autos do; RobotManager's next transition replaces it. */
    record Power(frc.robot.power.PowerState state) implements RoutineStep {}

    /**
     * The preload from the start: turn the shooter onto the hub from the pose (the mark, or a camera
     * fix where one is in view) and fire at the shot table's setting for the pose's distance, with no
     * camera-qualified aim to wait for. At least {@code minSeconds}, then until the hopper is clear,
     * {@code maxSeconds} at most.
     */
    record PresetShot(double minSeconds, double maxSeconds) implements RoutineStep {}

    /**
     * From here to the end of auto the drivetrain may coast: if auto ends with the robot still
     * driving, it glides on instead of braking. Teleop always starts braked.
     */
    record Glide() implements RoutineStep {}

    /**
     * Hold until the routine has been running {@code routineSeconds}; go on at once if it already has. Keeps a
     * partner's lane clear on the partner's clock rather than ours.
     */
    record WaitUntil(double routineSeconds) implements RoutineStep {}

    /**
     * An aimed volley that is over by {@code finishBySeconds} of the routine, however late it starts: at least
     * {@code minSeconds} if there is that long, none if that time has already gone.
     */
    record ShotBy(double minSeconds, double finishBySeconds) implements RoutineStep {}
}
