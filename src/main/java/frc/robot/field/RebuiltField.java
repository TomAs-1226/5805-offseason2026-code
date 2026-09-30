package frc.robot.field;

import frc.lib.catalyst.util.AllianceFlipUtil;
import java.util.List;
import org.wpilib.math.geometry.Rectangle2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.Units;

/**
 * The 2026 REBUILT field: team 581's measured zones, points and feed locations
 * (com.team581.util.FieldUtil and FeedLocation, shared/src/main/java/com/team581/util/), ported to WPILib
 * geometry ({@code org.wpilib.math.geometry}) and Catalyst's {@link AllianceFlipUtil}. 581's own
 * data and check logic are kept (constants and comments cite their names); their helper LIBRARIES
 * (Guava's ImmutableList, DogLog, ObstructionCalculator, Triangle2d, MathHelpers, autos.Point) are not -
 * this uses {@code java.util.List}, WPILib's {@link Rectangle2d}, and small private helpers instead.
 *
 * <p>581 authors every point for the Red alliance and mirrors to Blue with their own {@code pathflip}
 * (a 180-degree rotation about the field center). Here the Red-authored constant is kept (so it can be
 * checked against FieldUtil's literal numbers directly) and {@link AllianceFlipUtil#flip} - configured
 * below with this field's real dimensions - does the same 180-degree mirror; flip is its own inverse, so
 * using it to go Red-to-Blue instead of Blue-to-Red is the same formula, just run in the other direction.
 *
 * <p><b>Simplification:</b> 581's feed-path obstruction checks a straight line against
 * {@code FEEDING_OBSTRUCTIONS}: the Blue and Red hub-plus-net footprints (a trapezoid each, since the net
 * is wider than the hub) expanded outward 12 in by {@code ObstructionCalculator}'s polygon offset. That
 * offset needs a general convex-polygon library, which is exactly the kind of helper this port avoids.
 * Each hub's obstruction zone is instead its axis-aligned bounding {@link Rectangle2d} at the same 12 in
 * clearance - a superset of 581's trapezoid (never smaller), so this can only call a path obstructed where
 * 581's exact shape would too, or in a thin margin near the hub's front corners where 581's shape narrows
 * and this does not.
 */
public final class RebuiltField {

    /** 581: FieldUtil.FIELD_LENGTH_X / FIELD_WIDTH_Y - "field-dimensions" in the 2026-rebuilt-welded layout
     *  (org.wpilib.fields, {@code frc/2026-rebuilt-welded.json}), the field AprilTagFieldLayout NumbersAiming's
     *  BLUE_HUB/RED_HUB and X1's Hub.java are also measured against. */
    public static final double FIELD_LENGTH_X = 16.541;

    public static final double FIELD_WIDTH_Y = 8.069;

    static {
        // 581's pathflip is a 180-degree rotation about the field center - AllianceFlipUtil's ROTATIONAL
        // symmetry is the same transform. Configuring it here (rather than only from robot init, which this
        // port has no hook into) means flip() below is correct as soon as this class is touched, including
        // from a unit test that never runs Robot's init path. The library's own default (16.54 x 8.21) is
        // close but not this field's real width (8.069) - using it unconfigured would mirror Y off by 14 cm.
        AllianceFlipUtil.configure(FIELD_LENGTH_X, FIELD_WIDTH_Y, AllianceFlipUtil.Symmetry.ROTATIONAL);
    }

    // ---------------------------------------------------------------- alliance zone / obstacle line

    /** 581: FieldUtil.BLUE_STARTING_LINE_X. */
    private static final double BLUE_STARTING_LINE_X = Units.inchesToMeters(156.61);

    /** 581: FieldUtil.RED_STARTING_LINE_X. */
    private static final double RED_STARTING_LINE_X = FIELD_LENGTH_X - BLUE_STARTING_LINE_X;

    /** 581: FieldUtil.RED_TRENCH_BUMP_HUB_X = average(AprilTags.TAG_7.getX(), TAG_6.getX()) - "the x shared
     *  by the trenches, bumps, and hub" of the Red alliance. Tag X's from the 2026-rebuilt-welded layout:
     *  TAG_6 11.8779798, TAG_7 11.9528844; average 11.9154321. */
    private static final double RED_TRENCH_BUMP_HUB_X = 11.9154321;

    /** 581: FieldUtil.BLUE_TRENCH_BUMP_HUB_X = average(TAG_17.getX(), TAG_28.getX()). Tag X's: TAG_17
     *  4.6630844, TAG_28 4.5881798; average 4.6256321. */
    private static final double BLUE_TRENCH_BUMP_HUB_X = 4.6256321;

    /** 581: FieldUtil.isRobotInAllianceZone / getAllianceZoneX. The tighter of the two "home" checks - past
     *  581's starting line, not just past the trench/bump/hub obstacle (see {@link
     *  #pastObstacleTowardAllianceZone}, which is what NumbersAiming.Field.inAllianceZone actually answers). */
    public static boolean inAllianceZone(Translation2d robot, boolean red) {
        return red ? robot.getX() > RED_STARTING_LINE_X : robot.getX() < BLUE_STARTING_LINE_X;
    }

    /** 581: FieldUtil.isRobotPastObstacleTowardAllianceZone / getObstacleX. What AimingStatus.inAllianceZone()
     *  cites and RobotManager gates SCORE/FEED on: past the trench/bump/hub line toward home, which is closer
     *  to the field center than {@link #inAllianceZone}'s starting line and so trips first. */
    public static boolean pastObstacleTowardAllianceZone(Translation2d robot, boolean red) {
        return red ? robot.getX() > RED_TRENCH_BUMP_HUB_X : robot.getX() < BLUE_TRENCH_BUMP_HUB_X;
    }

    // ---------------------------------------------------------------- hubs and the feed-path obstruction

    /** 581: FieldUtil.RED_HUB_CENTER = (RED_TRENCH_BUMP_HUB_X, FIELD_WIDTH_Y / 2). */
    public static final Translation2d RED_HUB_CENTER =
            new Translation2d(RED_TRENCH_BUMP_HUB_X, FIELD_WIDTH_Y / 2.0);

    /** 581: FieldUtil.BLUE_HUB_CENTER. */
    public static final Translation2d BLUE_HUB_CENTER =
            new Translation2d(BLUE_TRENCH_BUMP_HUB_X, FIELD_WIDTH_Y / 2.0);

    /** 581: FieldUtil.HUB_WIDTH (the hub's own square footprint, front face). */
    private static final double HUB_WIDTH = Units.inchesToMeters(47.0);

    /** 581: FieldUtil.HUB_BACK_EDGE_TO_HUB_NET_GAP_X_WIDTH. */
    private static final double HUB_NET_GAP_X = Units.inchesToMeters(10.26);

    /** 581: FieldUtil.HUB_NET_Y_WIDTH (wider than HUB_WIDTH - the net flares past the hub's own square). */
    private static final double HUB_NET_Y_WIDTH = Units.inchesToMeters(58.41);

    /** 581: the 12 in expansion FieldUtil.FEEDING_OBSTRUCTIONS passes to ObstructionCalculator.fromTranslations. */
    private static final double FEED_OBSTRUCTION_CLEARANCE = Units.inchesToMeters(12.0);

    /** Bounding rectangle (see class javadoc) of 581's RED_HUB_CORNERS, expanded by
     *  FEED_OBSTRUCTION_CLEARANCE. The net (wider, HUB_NET_Y_WIDTH) faces -X toward mid-field; the hub's own
     *  square (narrower, HUB_WIDTH) faces +X toward the Red wall. */
    private static final Rectangle2d RED_HUB_CLEARANCE =
            new Rectangle2d(
                    new Translation2d(
                            RED_HUB_CENTER.getX() - HUB_WIDTH / 2.0 - HUB_NET_GAP_X - FEED_OBSTRUCTION_CLEARANCE,
                            RED_HUB_CENTER.getY() - HUB_NET_Y_WIDTH / 2.0 - FEED_OBSTRUCTION_CLEARANCE),
                    new Translation2d(
                            RED_HUB_CENTER.getX() + HUB_WIDTH / 2.0 + FEED_OBSTRUCTION_CLEARANCE,
                            RED_HUB_CENTER.getY() + HUB_NET_Y_WIDTH / 2.0 + FEED_OBSTRUCTION_CLEARANCE));

    /** Same as {@link #RED_HUB_CLEARANCE}; the Blue hub's net faces +X toward mid-field instead. */
    private static final Rectangle2d BLUE_HUB_CLEARANCE =
            new Rectangle2d(
                    new Translation2d(
                            BLUE_HUB_CENTER.getX() - HUB_WIDTH / 2.0 - FEED_OBSTRUCTION_CLEARANCE,
                            BLUE_HUB_CENTER.getY() - HUB_NET_Y_WIDTH / 2.0 - FEED_OBSTRUCTION_CLEARANCE),
                    new Translation2d(
                            BLUE_HUB_CENTER.getX() + HUB_WIDTH / 2.0 + HUB_NET_GAP_X + FEED_OBSTRUCTION_CLEARANCE,
                            BLUE_HUB_CENTER.getY() + HUB_NET_Y_WIDTH / 2.0 + FEED_OBSTRUCTION_CLEARANCE));

    /** 581: FieldUtil.isFeedPathObstructed - both hubs obstruct feeding regardless of alliance, exactly as
     *  FEEDING_OBSTRUCTIONS is built from both BLUE_HUB_CORNERS and RED_HUB_CORNERS unconditionally. */
    public static boolean feedPathObstructed(Translation2d from, Translation2d to) {
        return segmentIntersectsRect(from, to, RED_HUB_CLEARANCE)
                || segmentIntersectsRect(from, to, BLUE_HUB_CLEARANCE);
    }

    /** Liang-Barsky segment clipping against an unrotated rectangle's AABB; touching the perimeter counts,
     *  matching Rectangle2d.contains's own inclusive boundary. A small private stand-in for
     *  ObstructionCalculator.contains(start, end), which needed a BSP-region library for the general case
     *  this port does not; both of RebuiltField's rectangles are unrotated so the AABB is exact. */
    private static boolean segmentIntersectsRect(Translation2d a, Translation2d b, Rectangle2d rect) {
        if (rect.contains(a) || rect.contains(b)) {
            return true;
        }

        double minX = rect.getCenter().getX() - rect.getXWidth() / 2.0;
        double maxX = rect.getCenter().getX() + rect.getXWidth() / 2.0;
        double minY = rect.getCenter().getY() - rect.getYWidth() / 2.0;
        double maxY = rect.getCenter().getY() + rect.getYWidth() / 2.0;

        double dx = b.getX() - a.getX();
        double dy = b.getY() - a.getY();
        double[] p = {-dx, dx, -dy, dy};
        double[] q = {a.getX() - minX, maxX - a.getX(), a.getY() - minY, maxY - a.getY()};

        double t0 = 0.0;
        double t1 = 1.0;
        for (int i = 0; i < 4; i++) {
            if (p[i] == 0.0) {
                if (q[i] < 0.0) {
                    return false;
                }
            } else {
                double r = q[i] / p[i];
                if (p[i] < 0.0) {
                    t0 = Math.max(t0, r);
                } else {
                    t1 = Math.min(t1, r);
                }
            }
        }
        return t0 <= t1;
    }

    // ---------------------------------------------------------------- trench and trench-assist zones

    /** 581: FieldUtil.TRENCH_ZONE_LENGTH_X = TRENCH_LENGTH_X (47 in) + 27 in. */
    private static final double TRENCH_ZONE_LENGTH_X = Units.inchesToMeters(47.0) + Units.inchesToMeters(27.0);

    /** 581: FieldUtil.TRENCH_ZONE_LENGTH_Y. */
    private static final double TRENCH_ZONE_LENGTH_Y = Units.inchesToMeters(68.0);

    /** 581: FieldUtil.TRENCH_ASSIST_ZONE_LENGTH_X = TRENCH_LENGTH_X * 5. */
    private static final double TRENCH_ASSIST_ZONE_LENGTH_X = Units.inchesToMeters(47.0) * 5.0;

    /** 581: FieldUtil.TRENCH_ASSIST_ZONE_LENGTH_Y. */
    private static final double TRENCH_ASSIST_ZONE_LENGTH_Y = Units.inchesToMeters(85.0);

    /** 581: FieldUtil.BLUE_OUTPOST_TRENCH_CENTER = (BLUE_TRENCH_BUMP_HUB_X, AprilTags.TAG_7.getY()).
     *  TAG_7.y = 0.6444996 in the 2026-rebuilt-welded layout. */
    private static final Translation2d BLUE_OUTPOST_TRENCH_CENTER =
            new Translation2d(BLUE_TRENCH_BUMP_HUB_X, 0.6444996);

    /** 581: FieldUtil.BLUE_DEPOT_TRENCH_CENTER, at AprilTags.TAG_12.getY() = 7.4247756. */
    private static final Translation2d BLUE_DEPOT_TRENCH_CENTER =
            new Translation2d(BLUE_TRENCH_BUMP_HUB_X, 7.4247756);

    /** 581: FieldUtil.RED_DEPOT_TRENCH_CENTER, at AprilTags.TAG_17.getY() = 0.6444996. */
    private static final Translation2d RED_DEPOT_TRENCH_CENTER =
            new Translation2d(RED_TRENCH_BUMP_HUB_X, 0.6444996);

    /** 581: FieldUtil.RED_OUTPOST_TRENCH_CENTER, at AprilTags.TAG_22.getY() = 7.4247756. */
    private static final Translation2d RED_OUTPOST_TRENCH_CENTER =
            new Translation2d(RED_TRENCH_BUMP_HUB_X, 7.4247756);

    private static Rectangle2d zoneAround(Translation2d center, double xWidth, double yWidth) {
        return new Rectangle2d(
                new Translation2d(center.getX() - xWidth / 2.0, center.getY() - yWidth / 2.0),
                new Translation2d(center.getX() + xWidth / 2.0, center.getY() + yWidth / 2.0));
    }

    /** 581: FieldUtil.TRENCH_ZONES - all four trenches, both alliances; 581's inTrench checks all of them
     *  regardless of the robot's own alliance, and so does NumbersAiming.Field.nearTrench(x, y). */
    private static final List<Rectangle2d> TRENCH_ZONES =
            List.of(
                    zoneAround(BLUE_OUTPOST_TRENCH_CENTER, TRENCH_ZONE_LENGTH_X, TRENCH_ZONE_LENGTH_Y),
                    zoneAround(BLUE_DEPOT_TRENCH_CENTER, TRENCH_ZONE_LENGTH_X, TRENCH_ZONE_LENGTH_Y),
                    zoneAround(RED_DEPOT_TRENCH_CENTER, TRENCH_ZONE_LENGTH_X, TRENCH_ZONE_LENGTH_Y),
                    zoneAround(RED_OUTPOST_TRENCH_CENTER, TRENCH_ZONE_LENGTH_X, TRENCH_ZONE_LENGTH_Y));

    /** 581: FieldUtil.TRENCH_ASSIST_ZONES - the looser zone SwerveAssist uses to know when to start helping,
     *  bigger than TRENCH_ZONES around the same four centers. Not wired into NumbersAiming.Field: RobotManager
     *  already TODOs nearTrench() as "FieldUtil.inTrench + SwerveAssist.ableToTrenchAssist", and
     *  ableToTrenchAssist is more than zone containment (581 also reads heading/velocity there) and out of
     *  this port's scope - this only carries the zone half forward for whenever that lands. */
    private static final List<Rectangle2d> TRENCH_ASSIST_ZONES =
            List.of(
                    zoneAround(BLUE_OUTPOST_TRENCH_CENTER, TRENCH_ASSIST_ZONE_LENGTH_X, TRENCH_ASSIST_ZONE_LENGTH_Y),
                    zoneAround(BLUE_DEPOT_TRENCH_CENTER, TRENCH_ASSIST_ZONE_LENGTH_X, TRENCH_ASSIST_ZONE_LENGTH_Y),
                    zoneAround(RED_DEPOT_TRENCH_CENTER, TRENCH_ASSIST_ZONE_LENGTH_X, TRENCH_ASSIST_ZONE_LENGTH_Y),
                    zoneAround(RED_OUTPOST_TRENCH_CENTER, TRENCH_ASSIST_ZONE_LENGTH_X, TRENCH_ASSIST_ZONE_LENGTH_Y));

    /** 581: FieldUtil.inTrench. */
    public static boolean inTrench(Translation2d robot) {
        return TRENCH_ZONES.stream().anyMatch(zone -> zone.contains(robot));
    }

    /** 581: FieldUtil.getCurrentTrenchAssistZone(...).isPresent(). See {@link #TRENCH_ASSIST_ZONES}. */
    public static boolean inTrenchAssistZone(Translation2d robot) {
        return TRENCH_ASSIST_ZONES.stream().anyMatch(zone -> zone.contains(robot));
    }

    // ---------------------------------------------------------------- trench midpoints (581 SwerveAssist)

    /** 581: FieldUtil.TRENCH_LENGTH_X, the trench's length along the field. */
    private static final double TRENCH_LENGTH_X = Units.inchesToMeters(47.0);

    /**
     * 581: FieldUtil's ALLIANCE_ZONE_TRENCH_MIDPOINTS - each trench's alliance-zone mouth, half a trench from its
     * centre toward its own alliance wall. SwerveAssist centres the robot on the nearest one's y.
     */
    private static final List<Translation2d> ALLIANCE_ZONE_TRENCH_MIDPOINTS =
            List.of(
                    new Translation2d(BLUE_TRENCH_BUMP_HUB_X - TRENCH_LENGTH_X / 2.0, BLUE_OUTPOST_TRENCH_CENTER.getY()),
                    new Translation2d(BLUE_TRENCH_BUMP_HUB_X - TRENCH_LENGTH_X / 2.0, BLUE_DEPOT_TRENCH_CENTER.getY()),
                    new Translation2d(RED_TRENCH_BUMP_HUB_X + TRENCH_LENGTH_X / 2.0, RED_DEPOT_TRENCH_CENTER.getY()),
                    new Translation2d(RED_TRENCH_BUMP_HUB_X + TRENCH_LENGTH_X / 2.0, RED_OUTPOST_TRENCH_CENTER.getY()));

    /** 581: FieldUtil's NEUTRAL_ZONE_TRENCH_MIDPOINTS - each trench's neutral-zone mouth. */
    private static final List<Translation2d> NEUTRAL_ZONE_TRENCH_MIDPOINTS =
            List.of(
                    new Translation2d(BLUE_TRENCH_BUMP_HUB_X + TRENCH_LENGTH_X / 2.0, BLUE_OUTPOST_TRENCH_CENTER.getY()),
                    new Translation2d(BLUE_TRENCH_BUMP_HUB_X + TRENCH_LENGTH_X / 2.0, BLUE_DEPOT_TRENCH_CENTER.getY()),
                    new Translation2d(RED_TRENCH_BUMP_HUB_X - TRENCH_LENGTH_X / 2.0, RED_DEPOT_TRENCH_CENTER.getY()),
                    new Translation2d(RED_TRENCH_BUMP_HUB_X - TRENCH_LENGTH_X / 2.0, RED_OUTPOST_TRENCH_CENTER.getY()));

    /** 581: FieldUtil.getClosestAllianceZoneTrenchMidpoint. */
    public static Translation2d closestAllianceZoneTrenchMidpoint(Translation2d robot) {
        return robot.nearest(ALLIANCE_ZONE_TRENCH_MIDPOINTS);
    }

    /** 581: FieldUtil.getClosestNeutralZoneTrenchMidpoint. */
    public static Translation2d closestNeutralZoneTrenchMidpoint(Translation2d robot) {
        return robot.nearest(NEUTRAL_ZONE_TRENCH_MIDPOINTS);
    }

    // ---------------------------------------------------------------- bumps (581 FieldUtil)

    /** 581: FieldUtil.BUMP_LENGTH_X / BUMP_LENGTH_Y. */
    private static final double BUMP_LENGTH_X = Units.inchesToMeters(44.4);

    private static final double BUMP_LENGTH_Y = Units.inchesToMeters(73.0);

    /** 581: FieldUtil.TRENCH_LENGTH_Y and the 12 in barrier between a trench and its bump. */
    private static final double TRENCH_LENGTH_Y = Units.inchesToMeters(48.94);

    private static final double TRENCH_BUMP_BARRIER_LENGTH_Y = Units.inchesToMeters(12.0);

    /** 581: FieldUtil.BUMP_CENTER_Y_DISTANCE_FROM_WALL. */
    private static final double BUMP_CENTER_Y_FROM_WALL =
            TRENCH_LENGTH_Y + TRENCH_BUMP_BARRIER_LENGTH_Y + BUMP_LENGTH_Y / 2.0;

    /** 581: FieldUtil.BUMP_ASSIST_ZONE_LENGTH_X / _Y: three bumps long, one bump wide. */
    private static final double BUMP_ASSIST_ZONE_LENGTH_X = BUMP_LENGTH_X * 3.0;

    private static final double BUMP_ASSIST_ZONE_LENGTH_Y = BUMP_LENGTH_Y;

    /** The four bump centres, 581's BLUE_OUTPOST, BLUE_DEPOT, RED_OUTPOST, RED_DEPOT. */
    private static final Translation2d BLUE_OUTPOST_BUMP_CENTER =
            new Translation2d(BLUE_TRENCH_BUMP_HUB_X, BUMP_CENTER_Y_FROM_WALL);

    private static final Translation2d BLUE_DEPOT_BUMP_CENTER =
            new Translation2d(BLUE_TRENCH_BUMP_HUB_X, FIELD_WIDTH_Y - BUMP_CENTER_Y_FROM_WALL);

    private static final Translation2d RED_OUTPOST_BUMP_CENTER =
            new Translation2d(RED_TRENCH_BUMP_HUB_X, FIELD_WIDTH_Y - BUMP_CENTER_Y_FROM_WALL);

    private static final Translation2d RED_DEPOT_BUMP_CENTER =
            new Translation2d(RED_TRENCH_BUMP_HUB_X, BUMP_CENTER_Y_FROM_WALL);

    /** 581: FieldUtil.BUMP_ASSIST_ZONES. */
    private static final List<Rectangle2d> BUMP_ASSIST_ZONES =
            List.of(
                    zoneAround(BLUE_OUTPOST_BUMP_CENTER, BUMP_ASSIST_ZONE_LENGTH_X, BUMP_ASSIST_ZONE_LENGTH_Y),
                    zoneAround(BLUE_DEPOT_BUMP_CENTER, BUMP_ASSIST_ZONE_LENGTH_X, BUMP_ASSIST_ZONE_LENGTH_Y),
                    zoneAround(RED_OUTPOST_BUMP_CENTER, BUMP_ASSIST_ZONE_LENGTH_X, BUMP_ASSIST_ZONE_LENGTH_Y),
                    zoneAround(RED_DEPOT_BUMP_CENTER, BUMP_ASSIST_ZONE_LENGTH_X, BUMP_ASSIST_ZONE_LENGTH_Y));

    /**
     * 581: FieldUtil's HUB_SIDE_BUMP_POINTS and TRENCH_SIDE_BUMP_POINTS - on each bump's x, a sixth of the zone toward
     * the hub and toward the trench. A robot counts as driving at a bump when its velocity points at one of the two.
     */
    private static final List<Translation2d> HUB_SIDE_BUMP_POINTS =
            List.of(
                    BLUE_OUTPOST_BUMP_CENTER.plus(new Translation2d(0.0, BUMP_ASSIST_ZONE_LENGTH_Y / 6.0)),
                    BLUE_DEPOT_BUMP_CENTER.minus(new Translation2d(0.0, BUMP_ASSIST_ZONE_LENGTH_Y / 6.0)),
                    RED_DEPOT_BUMP_CENTER.plus(new Translation2d(0.0, BUMP_ASSIST_ZONE_LENGTH_Y / 6.0)),
                    RED_OUTPOST_BUMP_CENTER.minus(new Translation2d(0.0, BUMP_ASSIST_ZONE_LENGTH_Y / 6.0)));

    private static final List<Translation2d> TRENCH_SIDE_BUMP_POINTS =
            List.of(
                    BLUE_OUTPOST_BUMP_CENTER.minus(new Translation2d(0.0, BUMP_ASSIST_ZONE_LENGTH_Y / 6.0)),
                    BLUE_DEPOT_BUMP_CENTER.plus(new Translation2d(0.0, BUMP_ASSIST_ZONE_LENGTH_Y / 6.0)),
                    RED_DEPOT_BUMP_CENTER.minus(new Translation2d(0.0, BUMP_ASSIST_ZONE_LENGTH_Y / 6.0)),
                    RED_OUTPOST_BUMP_CENTER.plus(new Translation2d(0.0, BUMP_ASSIST_ZONE_LENGTH_Y / 6.0)));

    /** 581: FieldUtil.getCurrentBumpAssistZone(...).isPresent(). */
    public static boolean inBumpAssistZone(Translation2d robot) {
        return BUMP_ASSIST_ZONES.stream().anyMatch(zone -> zone.contains(robot));
    }

    /** 581: FieldUtil.getClosestHubSideBumpPoint. */
    public static Translation2d closestHubSideBumpPoint(Translation2d robot) {
        return robot.nearest(HUB_SIDE_BUMP_POINTS);
    }

    /** 581: FieldUtil.getClosestTrenchSideBumpPoint. */
    public static Translation2d closestTrenchSideBumpPoint(Translation2d robot) {
        return robot.nearest(TRENCH_SIDE_BUMP_POINTS);
    }

    // ---------------------------------------------------------------- feed locations and the backup rule

    /** 581: FieldUtil.FEED_LEFT_POSE = Point.ofRed(new Pose2d(15.75, 3.0, ...)). */
    private static final Translation2d FEED_LEFT_RED = new Translation2d(15.75, 3.0);

    /** 581: FieldUtil.FEED_RIGHT_POSE = Point.ofRed(new Pose2d(15.75, FIELD_WIDTH_Y - 3.0, ...)). */
    private static final Translation2d FEED_RIGHT_RED = new Translation2d(15.75, FIELD_WIDTH_Y - 3.0);

    /** 581: FieldUtil.BACKUP_FEED_LEFT_POSE = Point.ofRed(new Pose2d(15.15, 1.0, ...)). */
    private static final Translation2d BACKUP_FEED_LEFT_RED = new Translation2d(15.15, 1.0);

    /** 581: FieldUtil.BACKUP_FEED_RIGHT_POSE = Point.ofRed(new Pose2d(15.15, 7.1, ...)). */
    private static final Translation2d BACKUP_FEED_RIGHT_RED = new Translation2d(15.15, 7.1);

    /** 581's FeedLocation.LEFT, this alliance. */
    public static Translation2d feedLeft(boolean red) {
        return red ? FEED_LEFT_RED : AllianceFlipUtil.flip(FEED_LEFT_RED);
    }

    /** 581's FeedLocation.RIGHT, this alliance. */
    public static Translation2d feedRight(boolean red) {
        return red ? FEED_RIGHT_RED : AllianceFlipUtil.flip(FEED_RIGHT_RED);
    }

    /** 581's FeedLocation.BACKUP_LEFT, this alliance. */
    public static Translation2d backupFeedLeft(boolean red) {
        return red ? BACKUP_FEED_LEFT_RED : AllianceFlipUtil.flip(BACKUP_FEED_LEFT_RED);
    }

    /** 581's FeedLocation.BACKUP_RIGHT, this alliance. */
    public static Translation2d backupFeedRight(boolean red) {
        return red ? BACKUP_FEED_RIGHT_RED : AllianceFlipUtil.flip(BACKUP_FEED_RIGHT_RED);
    }

    /** 581: FeedLocation.closest's side pick, before the backup substitution - whichever of LEFT/RIGHT is
     *  closer in Y ties to LEFT, matching {@code Math.min(dLeft, dRight) == dLeft}. */
    private static boolean closerToLeft(Translation2d robot, boolean red) {
        double dLeft = Math.abs(robot.getY() - feedLeft(red).getY());
        double dRight = Math.abs(robot.getY() - feedRight(red).getY());
        return dLeft <= dRight;
    }

    /** The LEFT-or-RIGHT feed location {@link #closestFeedLocation} would aim at before the backup rule
     *  applies - what NumbersAiming.Field.feedPathClear checks, i.e. "is feeding from here, at whichever spot
     *  we would currently pick, actually going to be clear." */
    public static Translation2d primaryFeedLocation(Translation2d robot, boolean red) {
        return closerToLeft(robot, red) ? feedLeft(red) : feedRight(red);
    }

    /** 581: FeedLocation.closest - the nearer of LEFT/RIGHT by Y, or that side's BACKUP when 581's
     *  isFeedPathObstructed says the straight path there is blocked. */
    public static Translation2d closestFeedLocation(Translation2d robot, boolean red) {
        boolean left = closerToLeft(robot, red);
        Translation2d primary = left ? feedLeft(red) : feedRight(red);
        Translation2d backup = left ? backupFeedLeft(red) : backupFeedRight(red);
        return feedPathObstructed(robot, primary) ? backup : primary;
    }

    private RebuiltField() {}
}
