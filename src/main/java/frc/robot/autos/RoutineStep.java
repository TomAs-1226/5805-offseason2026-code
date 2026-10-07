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

    /**
     * Drive through {@code bluePoints} (blue frame) without stopping at each one, with {@link PathFollower}:
     * the first point is where the leg starts, and the heading turns along it as the points say.
     *
     * <p>{@code request}, if there is one, is issued once as the robot passes point {@code
     * requestAtPoint} without slowing for it: the intake comes out as the robot clears the trench.
     */
    record DrivePath(String label, java.util.List<PathPoint> bluePoints, double timeoutSeconds,
            int requestAtPoint, RobotRequest request) implements RoutineStep {

        /** A path that asks for nothing on the way. */
        public DrivePath(String label, java.util.List<PathPoint> bluePoints, double timeoutSeconds) {
            this(label, bluePoints, timeoutSeconds, -1, null);
        }
    }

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
    record AimedShot(double minSeconds, double maxSeconds) implements RoutineStep {}

    /** Ask the power manager for {@code state}, as 581's autos do; RobotManager's next transition replaces it. */
    record Power(frc.robot.power.PowerState state) implements RoutineStep {}
}
