package frc.robot.field;

import frc.robot.aiming.NumbersAiming;
import java.util.function.BooleanSupplier;
import org.wpilib.math.geometry.Translation2d;

/**
 * Plugs {@link RebuiltField} into the seam {@link NumbersAiming#setField} takes: 581's FieldUtil questions,
 * answered from this alliance's field geometry. {@code red} is asked fresh on every call rather than read
 * once, and never falls back to Catalyst's {@code RobotState.isRed()} - so a test (or a driver station that
 * changes alliance mid-session) always gets the current answer, for either alliance, without touching global
 * state.
 */
public final class RebuiltFieldAnswers implements NumbersAiming.Field {

    private final BooleanSupplier red;

    public RebuiltFieldAnswers(BooleanSupplier red) {
        this.red = red;
    }

    /** 581: FieldUtil.isRobotPastObstacleTowardAllianceZone - see RebuiltField.pastObstacleTowardAllianceZone
     *  for why this is the obstacle line and not FieldUtil's (stricter) starting line. */
    @Override
    public boolean inAllianceZone(double x, double y) {
        return RebuiltField.pastObstacleTowardAllianceZone(new Translation2d(x, y), red.getAsBoolean());
    }

    /** 581: !FieldUtil.isFeedPathObstructed, against whichever feed location {@link #feedTarget} would
     *  currently pick before any backup substitution - see RebuiltField.primaryFeedLocation. */
    @Override
    public boolean feedPathClear(double x, double y) {
        Translation2d robot = new Translation2d(x, y);
        boolean isRed = red.getAsBoolean();
        return !RebuiltField.feedPathObstructed(robot, RebuiltField.primaryFeedLocation(robot, isRed));
    }

    /** 581: FieldUtil.inTrench (the SwerveAssist.ableToTrenchAssist half of AimingStatus.nearTrench() is not
     *  ported - see RebuiltField.TRENCH_ASSIST_ZONES). */
    @Override
    public boolean nearTrench(double x, double y) {
        return RebuiltField.inTrench(new Translation2d(x, y));
    }

    /** 581: FeedLocation.closest, including its backup rule. */
    @Override
    public double[] feedTarget(double x, double y) {
        Translation2d target = RebuiltField.closestFeedLocation(new Translation2d(x, y), red.getAsBoolean());
        return new double[] {target.getX(), target.getY()};
    }
}
