package frc.robot.hood;

import frc.lib.catalyst.util.InterpolatingTable;

/**
 * The hood angle a shot needs, by distance: team 581's {@code ShooterHoodConfig} tables for this robot (comp-bot,
 * 2026-09-18). Degrees in the hood's own frame, 11 against the retracted stop; {@link Hood#setAngleDeg} clamps them
 * to [13, 45], so the 12.5 at 1.42 m becomes 13 on the robot, as it does on 581's. The distances are from the robot's
 * centre, as 581 measured them. 581's source marks the table "Update interpolating map numbers later": it is their
 * working table, not a final one.
 *
 * <p>Catalyst's {@link InterpolatingTable} clamps outside its range, as 581's InterpolatingDoubleTreeMap does.
 */
public final class HoodConfig {

    /** Distance to the hub, m -> hood angle, deg. */
    public static final InterpolatingTable DISTANCE_TO_SCORE_DEG =
            new InterpolatingTable().add(4.92, 33.0).add(3.46, 29.0).add(2.38, 20.0).add(1.42, 12.5);

    /** Distance to the feed location, m -> hood angle, deg. */
    public static final InterpolatingTable DISTANCE_TO_FEED_DEG =
            new InterpolatingTable().add(6.0, 35.0).add(8.71, 40.0).add(13.6, 40.0);

    /** Requested shuttle loft; Hood applies the measured travel and stall limits below this ceiling. */
    public static final double SHUTTLE_MAX_HOOD_DEG = Hood.MAX_ANGLE_DEG;

    private HoodConfig() {}
}
