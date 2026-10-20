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
    /** Small pose noise at midfield must not alternate between opposite shuttle destinations. */
    static final double FEED_SIDE_HYSTERESIS_M = 0.25;
    private Boolean selectedLeft;
    private boolean selectedRed;

    public RebuiltFieldAnswers(BooleanSupplier red) {
        this.red = red;
    }

    /** 581: FieldUtil.isRobotPastObstacleTowardAllianceZone - see RebuiltField.pastObstacleTowardAllianceZone
     *  for why this is the obstacle line and not FieldUtil's (stricter) starting line. */
    @Override
    public boolean inAllianceZone(double x, double y) {
        return RebuiltField.pastObstacleTowardAllianceZone(new Translation2d(x, y), red.getAsBoolean());
    }

    /** Check the same selected primary/backup destination the aiming solve actually targets. */
    @Override
    public boolean feedPathClear(double x, double y) {
        Translation2d robot = new Translation2d(x, y);
        return !RebuiltField.feedPathObstructed(robot, selectedFeedTarget(robot));
    }

    /** 581: FieldUtil.inTrench (the SwerveAssist.ableToTrenchAssist half of AimingStatus.nearTrench() is not
     *  ported - see RebuiltField.TRENCH_ASSIST_ZONES). */
    @Override
    public boolean nearTrench(double x, double y) {
        return RebuiltField.inTrench(new Translation2d(x, y));
    }

    /** Prefer an existing cornerward destination, retaining the obstruction-safe wall-lane fallback. */
    @Override
    public double[] feedTarget(double x, double y) {
        Translation2d target = selectedFeedTarget(new Translation2d(x, y));
        return new double[] {target.getX(), target.getY()};
    }

    private Translation2d selectedFeedTarget(Translation2d robot) {
        boolean isRed = red.getAsBoolean();
        Translation2d left = RebuiltField.feedLeft(isRed);
        Translation2d right = RebuiltField.feedRight(isRed);
        double middleY = (left.getY() + right.getY()) * 0.5;
        // Express the side in the alliance's frame; Blue rotates the field by 180 degrees.
        double leftward = Math.copySign(1.0, left.getY() - right.getY()) * (robot.getY() - middleY);
        if (selectedLeft == null || selectedRed != isRed) {
            selectedLeft = leftward >= 0.0;
            selectedRed = isRed;
        } else if (leftward > FEED_SIDE_HYSTERESIS_M) {
            selectedLeft = true;
        } else if (leftward < -FEED_SIDE_HYSTERESIS_M) {
            selectedLeft = false;
        }
        Translation2d primary = selectedLeft ? left : right;
        Translation2d corner = selectedLeft
                ? RebuiltField.backupFeedLeft(isRed) : RebuiltField.backupFeedRight(isRed);
        if (!RebuiltField.feedPathObstructed(robot, corner)) return corner;
        if (!RebuiltField.feedPathObstructed(robot, primary)) return primary;
        // Keep a deterministic aim target while blocked; feedPathClear checks this exact path and
        // prevents transport. Never silently choose the other side through an obstructing hub.
        return corner;
    }
}
