package frc.robot.aiming;

import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import frc.robot.managers.AimingStatus;
import frc.robot.managers.RobotManagerState;
import frc.robot.shooter.ShooterConfig;
import java.util.function.DoubleUnaryOperator;

/**
 * When Numbers aims, at what, and the answers RobotManager asks for before it feeds a shot.
 *
 * <p>As team 581's Swerve does for this robot: it aims through the scoring states (WARMUP_SCORE, PREPARE_SCORE, SCORE -
 * at the alliance's hub) and the feeding states (WARMUP_FEED, PREPARE_FEED, FEED - at the closest feed location), and
 * not in the FALLBACK or FORCE shots, which aim from a preset point with the localization unhealthy or bypass the
 * interlocks. The field questions (alliance zone, feed path, trench, feed location) are 581's FieldUtil's, plugged in
 * through {@link Field}; until they are, they give RobotManager's placeholder answers and feeding does not aim.
 *
 * <p>Call {@link #update} once a loop before RobotManager's, then {@link #drive} from the drive command: true means it
 * drove the swerve this loop, false that the caller should drive as it does without aiming.
 */
public final class NumbersAiming implements AimingStatus {

    /** The 2026 REBUILT hub centres, field metres (WPILib's 2026-rebuilt-welded layout; the X1's Hub.java). */
    public static final double[] BLUE_HUB = {4.6255, 4.0346};
    public static final double[] RED_HUB = {11.9155, 4.0346};

    /** 581's FieldUtil questions, answered from the robot's field position. */
    public interface Field {
        boolean inAllianceZone(double x, double y);

        boolean feedPathClear(double x, double y);

        boolean nearTrench(double x, double y);

        /** The feed location to lob toward from here, field metres; null when there is none. */
        double[] feedTarget(double x, double y);
    }

    private final ShotAim aim;
    private final AimedDrive aimedDrive;
    private final ShotRangeAlign rangeAlign = ShotRangeAlign.forNumbers();
    private Field field;
    private java.util.function.BooleanSupplier steady;
    private DoubleUnaryOperator scoreTof;
    private DoubleUnaryOperator feedTof;
    private double x = Double.NaN;
    private double y = Double.NaN;
    private double headingRad = Double.NaN;
    private double speedMps;
    private boolean red;
    private boolean trackDriveOwnership;
    private boolean driveApplied;

    /** Production uses actual yaw ownership; isolated arithmetic models assume their requests are applied. */
    public void trackDriveOwnership() {
        trackDriveOwnership = true;
    }

    public NumbersAiming(ShotAim aim, AimedDrive aimedDrive) {
        this.aim = aim;
        this.aimedDrive = aimedDrive;
    }

    public ShotAim shotAim() {
        return aim;
    }

    /** 581's Imu.accelerationLowEnoughToShoot(), answered by the robot's ShotSteadiness; the stub's answer until set. */
    public void setSteadiness(java.util.function.BooleanSupplier steady) {
        this.steady = steady;
    }

    /** The shot table's trustworthy range, for the auto-align. */
    public ShotRangeAlign rangeAlign() {
        return rangeAlign;
    }

    /** This alliance's hub centre, field metres. */
    public double[] hub() {
        return red ? RED_HUB : BLUE_HUB;
    }

    /**
     * Where to drive to put the robot at a distance the shot table was measured over, or {@code null}
     * when there is nothing trustworthy to say.
     *
     * <p>Uses the pose {@link #update} was last given, so it answers for this loop and not for whenever
     * the caller happens to ask.
     */
    public double[] rangeAlignTarget() {
        double[] h = hub();
        return rangeAlign.target(x, y, h[0], h[1]);
    }

    /** Whether the robot is already at a distance the shot table covers. */
    public boolean inShotRange() {
        double[] h = hub();
        return rangeAlign.inRange(Math.hypot(x - h[0], y - h[1]));
    }

    /** Plug in 581's FieldUtil once it is on the robot. */
    public void setField(Field field) {
        this.field = field;
    }

    private java.util.function.BooleanSupplier posePlaced = () -> true;
    private java.util.function.BooleanSupplier poseUsable = () -> true;

    /** A normal shot may turn toward a field target only while the fused pose is usable. */
    public void setPoseUsable(java.util.function.BooleanSupplier poseUsable) {
        this.poseUsable = poseUsable;
    }

    /**
     * Whether the pose has ever been placed (by a camera, or an auto's start). While it has not, the robot
     * is taken to be in its own alliance zone: that is where it is set down, and the origin it boots at is
     * outside Red's, which turned the driver's shot into a feed.
     */
    public void setPosePlaced(java.util.function.BooleanSupplier posePlaced) {
        this.posePlaced = posePlaced;
    }

    /**
     * The shot's time of flight by distance, m to s: into the hub when scoring, to the feed location when feeding
     * (ShooterConfig's DISTANCE_TO_SCORE_TOF and DISTANCE_TO_FEED_TOF). Null leads nothing: aims at the goal itself.
     */
    public void setTimeOfFlightTables(DoubleUnaryOperator score, DoubleUnaryOperator feed) {
        scoreTof = score;
        feedTof = feed;
        if (aim.active()) {
            aim.setTimeOfFlight(aim.mode() == ShotAim.Mode.SCORE ? scoreTof : feedTof);
        }
    }

    /** The mode a RobotManager state aims in, or null for no aim. */
    public static ShotAim.Mode modeFor(RobotManagerState state) {
        return switch (state) {
            case WARMUP_SCORE, PREPARE_SCORE, SCORE -> ShotAim.Mode.SCORE;
            case WARMUP_FEED, PREPARE_FEED, FEED -> ShotAim.Mode.FEED;
            default -> null;
        };
    }

    /**
     * One loop, before RobotManager's.
     *
     * @param driverVx the driver's velocity on the field (Blue Alliance frame; see AimedDrive.toField), m/s
     * @param speedMps the robot's measured speed over the field, m/s
     */
    public void update(double now, RobotManagerState state, boolean red, double x, double y, double headingRad,
            double gyroRateRadps, double driverVx, double driverVy, double speedMps) {
        updateMotion(now, state, red, x, y, headingRad, gyroRateRadps, driverVx, driverVy, speedMps, null, now);
    }

    /**
     * Production motion input. Chassis observations are robot-relative; rotate them by the current
     * Blue-field heading, without an operator/alliance flip. Driver commands remain separate.
     */
    public void updateMeasuredMotion(double now, RobotManagerState state, boolean red, double x, double y,
            double headingRad, double gyroRateRadps, double driverVx, double driverVy,
            double measuredRobotVx, double measuredRobotVy) {
        updateMeasuredMotion(now, state, red, x, y, headingRad, gyroRateRadps, driverVx, driverVy,
                measuredRobotVx, measuredRobotVy, now);
    }

    /** Production preserves the coherent native/Physics Core sensor-frame timestamp. */
    public void updateMeasuredMotion(double now, RobotManagerState state, boolean red, double x, double y,
            double headingRad, double gyroRateRadps, double driverVx, double driverVy,
            double measuredRobotVx, double measuredRobotVy, double sampleTimestamp) {
        double c = Math.cos(headingRad);
        double s = Math.sin(headingRad);
        double[] measuredField = {measuredRobotVx * c - measuredRobotVy * s,
                measuredRobotVx * s + measuredRobotVy * c};
        updateMotion(now, state, red, x, y, headingRad, gyroRateRadps, driverVx, driverVy,
                Math.hypot(measuredRobotVx, measuredRobotVy), measuredField, sampleTimestamp);
    }

    private void updateMotion(double now, RobotManagerState state, boolean red, double x, double y,
            double headingRad, double gyroRateRadps, double driverVx, double driverVy, double speedMps,
            double[] measuredField, double sampleTimestamp) {
        this.x = x;
        this.y = y;
        this.headingRad = headingRad;
        this.speedMps = speedMps;
        this.red = red;
        if (trackDriveOwnership) {
            aim.tracker().setControlApplied(driveApplied);
            driveApplied = false;
        }
        ShotAim.Mode mode = poseUsable.getAsBoolean() ? modeFor(state) : null;
        double[] target = mode == null ? null
                : mode == ShotAim.Mode.SCORE ? (red ? RED_HUB : BLUE_HUB)
                : field != null ? field.feedTarget(x, y) : null;
        if (mode == null || target == null) {
            if (aim.active()) {
                aim.stop();
                AimPublisher.turretEnded();
                AimPublisher.idle();
            }
            return;
        }
        if (!aim.active() || aim.mode() != mode) {
            aim.setTimeOfFlight(mode == ShotAim.Mode.SCORE ? scoreTof : feedTof);
            aim.start(mode, now);
        }
        if (measuredField == null) {
            aim.update(now, x, y, headingRad, gyroRateRadps, driverVx, driverVy, target[0], target[1]);
        } else {
            aim.updateMeasuredMotion(now, x, y, headingRad, gyroRateRadps, driverVx, driverVy,
                    measuredField[0], measuredField[1], target[0], target[1], sampleTimestamp);
        }
        publish(target);
    }

    /** Drive the swerve at the aim this loop; false when there is no aim and the caller should drive as usual. */
    public boolean drive(SwerveDrivetrain<?, ?, ?> drivetrain) {
        boolean applied = aim.active() && aimedDrive.apply(drivetrain, aim);
        driveApplied |= applied;
        return applied;
    }

    /** The distance for the shooter's speed and hood, m, while aiming; NaN otherwise. */
    public double distanceM() {
        return aim.active() ? aim.distanceM() : Double.NaN;
    }

    /**
     * The distance RobotManager sets the scoring speed and hood for, m: the aim's, to the led goal, while it aims at
     * the hub (581's scoringParameters.distance()), else the robot's to the hub; NaN before a pose.
     */
    public double scoringDistanceM() {
        if (aim.active() && aim.mode() == ShotAim.Mode.SCORE && Double.isFinite(aim.distanceM())) {
            return aim.distanceM();
        }
        return distanceToHubM();
    }

    /** As {@link #scoringDistanceM}, for feeding: the aim's while it feeds, else the robot's to the feed location. */
    public double feedingDistanceM() {
        if (aim.active() && aim.mode() == ShotAim.Mode.FEED && Double.isFinite(aim.distanceM())) {
            return aim.distanceM();
        }
        return distanceToFeedTargetM();
    }

    private void publish(double[] target) {
        HeadingTracker.Aim a = aim.tracker().aim();
        if (a == null) {
            AimPublisher.publishTurret(false, Double.NaN, "stick");
            AimPublisher.idle();
            return;
        }
        // Ready as RobotManager's gate means it: on target by the time a ball has gone from the feeder to the shooter.
        boolean ready = aim.atGoal(ShooterConfig.FEEDER_TO_SHOOTER_TRAVEL_TIME);
        double errorDeg = Math.toDegrees(HeadingTracker.wrap(aim.robotDirectionRad() - headingRad));
        AimPublisher.publish(AimPublisher.state(true, ready, speedMps), target, new double[] {a.aimX(), a.aimY()},
                errorDeg, aim.distanceM(), a.timeOfFlightS());
        double cap = aim.capMps();
        AimPublisher.publishTurret(ready, speedMps > 0.1 && Double.isFinite(cap) && aim.shaper().limiting() ? cap : Double.NaN,
                "V8");
    }

    // ---------------------------------------------------------------- AimingStatus

    @Override
    public boolean atGoal(double lookaheadS) {
        // Not aiming (a fallback or forced shot) there is no aim to hold the heading to: RobotManager's old answer.
        return aim.active() ? aim.atGoal(lookaheadS) : STUBS.atGoal(lookaheadS);
    }

    @Override
    public boolean movingBeyondSafeSpeed() {
        return aim.movingBeyondSafeSpeed(speedMps);
    }

    @Override
    public boolean driverStillDecidingSotm() {
        return aim.driverStillDecidingSotm();
    }

    @Override
    public boolean nearGoalAngle(double toleranceDeg) {
        return aim.active() ? aim.nearGoalAngle(headingRad, Math.toRadians(toleranceDeg)) : STUBS.nearGoalAngle(toleranceDeg);
    }

    @Override
    public boolean isMoving() {
        return ShotAim.isMoving(speedMps);
    }

    @Override
    public boolean inAllianceZone() {
        if (!posePlaced.getAsBoolean()) {
            return true;
        }
        return field != null && Double.isFinite(x) ? field.inAllianceZone(x, y) : STUBS.inAllianceZone();
    }

    @Override
    public boolean inSafeFeedingLocation() {
        return field != null && Double.isFinite(x) ? field.feedPathClear(x, y) : STUBS.inSafeFeedingLocation();
    }

    @Override
    public boolean nearTrench() {
        return field != null && Double.isFinite(x) ? field.nearTrench(x, y) : STUBS.nearTrench();
    }

    @Override
    public boolean imuAccelerationLowEnoughToShoot() {
        return steady == null ? STUBS.imuAccelerationLowEnoughToShoot() : steady.getAsBoolean();
    }

    @Override
    public double distanceToHubM() {
        double[] hub = red ? RED_HUB : BLUE_HUB;
        return Math.hypot(hub[0] - x, hub[1] - y);
    }

    @Override
    public double distanceToFeedTargetM() {
        double[] target = field != null && Double.isFinite(x) ? field.feedTarget(x, y) : null;
        return target == null ? Double.NaN : Math.hypot(target[0] - x, target[1] - y);
    }
}
