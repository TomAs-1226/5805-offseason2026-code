package frc.robot.managers;

/**
 * What RobotManager asks the aim and the field before it feeds a shot - the questions team 581's RobotManager asks its
 * Swerve, Localization and FieldUtil. The robot's composition root answers them from the live aim ({@code
 * frc.robot.aiming.ShotAim}) and the field geometry; until it does, {@link #STUBS} gives the answers RobotManager's
 * placeholders always gave, so nothing changes by adding this.
 */
public interface AimingStatus {

    /** The heading will be on the shot within {@code lookaheadS} (the ball's trip from feeder to shooter). */
    boolean atGoal(double lookaheadS);

    /** Moving faster than the shot allows. */
    boolean movingBeyondSafeSpeed();

    /** The driver has just started moving in a scoring or feeding stretch and may still stop. */
    boolean driverStillDecidingSotm();

    /** The robot's front is within {@code toleranceDeg} of the heading the shot needs. */
    boolean nearGoalAngle(double toleranceDeg);

    /** Moving at all, over 0.2 m/s. */
    boolean isMoving();

    /** Past the obstacle toward our alliance zone (581: FieldUtil.isRobotPastObstacleTowardAllianceZone). */
    boolean inAllianceZone();

    /** Nothing between the robot and the feed location (581: !FieldUtil.isFeedPathObstructed). */
    boolean inSafeFeedingLocation();

    /** In, or about to go through, the trench (581: FieldUtil.inTrench || SwerveAssist.ableToTrenchAssist). */
    boolean nearTrench();

    /** Not accelerating too hard for the shot (581: Localization.imu.accelerationLowEnoughToShoot). */
    boolean imuAccelerationLowEnoughToShoot();

    /** From the robot's centre to our hub, m; NaN when unknown (581: robotPose to FieldUtil.HUB_POSE). */
    double distanceToHubM();

    /** From the robot's centre to the feed location it would lob to, m; NaN when unknown (581: to FeedLocation.closest). */
    double distanceToFeedTargetM();

    /** The answers RobotManager's placeholders gave before anything answered for real. */
    AimingStatus STUBS = new AimingStatus() {
        @Override public boolean atGoal(double lookaheadS) { return true; }
        @Override public boolean movingBeyondSafeSpeed() { return false; }
        @Override public boolean driverStillDecidingSotm() { return false; }
        @Override public boolean nearGoalAngle(double toleranceDeg) { return true; }
        @Override public boolean isMoving() { return false; }
        @Override public boolean inAllianceZone() { return true; }
        @Override public boolean inSafeFeedingLocation() { return true; }
        @Override public boolean nearTrench() { return false; }
        @Override public boolean imuAccelerationLowEnoughToShoot() { return true; }
        @Override public double distanceToHubM() { return Double.NaN; }
        @Override public double distanceToFeedTargetM() { return Double.NaN; }
    };
}
