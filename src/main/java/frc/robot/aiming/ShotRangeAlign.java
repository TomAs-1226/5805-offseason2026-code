package frc.robot.aiming;

import frc.lib.catalyst.logging.CatalystLog;

/**
 * Auto-align: the translation half of aiming, which {@link ShotAim} does not do.
 *
 * <h2>What it is for</h2>
 *
 * <p>{@link ShotAim} keeps the robot <em>pointed</em> at the goal while the driver moves, and it does that well. What
 * it cannot do is fix where the driver is standing. A shot table is not equally good at every distance: it was
 * measured at a set of distances, it is interpolated between them, and it is extrapolated — clamped, in
 * {@code InterpolatingTable} — outside them. A shot from 8 m when the table stops at 7 m is a shot taken with the 7 m
 * numbers, and it misses in a way no amount of heading accuracy fixes.
 *
 * <p>So this answers a different question: <b>from here, where is the nearest place the shot is trustworthy?</b> It
 * returns a field point, and the caller drives there with Catalyst's own follower while {@code ShotAim} keeps the
 * heading. It commands nothing itself.
 *
 * <h2>Radially, on purpose</h2>
 *
 * <p>The point it returns is on the line between the robot and the hub — move straight in or straight out, never
 * around. Three reasons, and the third is the one that matters:
 *
 * <ul>
 *   <li>It is the shortest path to a trustworthy distance.
 *   <li>The bearing to the goal barely changes along it, so the heading loop is not fighting the translation.
 *   <li><b>It never crosses the field laterally.</b> A "nearest point on a ring" that is allowed to move
 *       tangentially will happily route a robot through the middle of the field, through traffic, to reach a spot
 *       that is geometrically closer. Radial motion cannot do that: it only ever changes how far away the robot is.
 * </ul>
 *
 * <h2>What it refuses to do</h2>
 *
 * <p>It returns {@code null} rather than a guess whenever the answer would be invented — no pose, a pose on top of
 * the hub (no direction to move along), a target that would leave the field, or a robot already close enough that
 * moving would be noise. A caller that gets {@code null} drives as it would without aligning. That is the same
 * fail-safe shape {@link AimedDrive#apply} uses: when the algorithm has nothing trustworthy to say, the driver keeps
 * the robot.
 *
 * @since 2026
 */
public final class ShotRangeAlign {

    /**
     * The field, for the bounds check. REBUILT's real size, as {@code CatalystMath.FIELD_LENGTH}/{@code FIELD_WIDTH}
     * have it — 16.541 x 8.069 m, not 2024's 8.21 m width.
     */
    public static final double FIELD_LENGTH_M = 16.541;

    public static final double FIELD_WIDTH_M = 8.069;

    /**
     * How far inside the field wall the target must sit, metres.
     *
     * <p>Half Numbers' diagonal plus a margin: a target the robot's centre can reach without its corner in the wall.
     * Assumed rather than measured from the frame, so it is generous.
     */
    public static final double WALL_MARGIN_M = 0.6;

    /** Inside this of the wanted distance, aligning would be chasing noise. Metres. */
    public static final double DEADBAND_M = 0.15;

    /**
     * Never ask the robot to go nearer the hub than this, metres.
     *
     * <p>The hub is a physical structure and the shot table's near end is not the same thing as "you can stand
     * here". Assumed; check against the real hub before trusting it.
     */
    public static final double MIN_STANDOFF_M = 1.2;

    private final double nearM;
    private final double farM;
    private final double preferredM;

    /**
     * @param nearM      the nearest distance the shot table was measured at
     * @param farM       the farthest distance the shot table was measured at
     * @param preferredM where inside that range to aim for when the robot is outside it — the distance the shot is
     *                   most confident at, which is not necessarily the middle
     */
    public ShotRangeAlign(double nearM, double farM, double preferredM) {
        if (!(Double.isFinite(nearM) && Double.isFinite(farM) && Double.isFinite(preferredM))) {
            throw new IllegalArgumentException("shot range must be finite: " + nearM + ".." + farM + " pref " + preferredM);
        }
        if (farM <= nearM) {
            throw new IllegalArgumentException("shot range is empty or inverted: " + nearM + ".." + farM);
        }
        this.nearM = Math.max(nearM, MIN_STANDOFF_M);
        this.farM = farM;
        // Clamped rather than rejected: a preferred distance outside the measured range is a configuration slip, and
        // refusing to construct would take auto-align away entirely over a number that has an obvious best reading.
        this.preferredM = Math.min(Math.max(preferredM, this.nearM), farM);
    }

    /**
     * The align for Numbers' own scoring table.
     *
     * <p>The range is 1.42 m to 4.92 m, the near and far ends of {@code ShooterConfig.DISTANCE_TO_SCORE_RPM}. Beyond
     * them {@code InterpolatingTable} clamps, so a shot from 8 m is taken with the 4.92 m numbers and misses by more
     * than any heading accuracy can recover.
     *
     * <p>The preferred distance is <b>3.46 m, which is a measured point in the table</b>, not the middle of the range
     * and not an interpolation between points. The table's four samples are 1.42, 2.79, 3.46 and 4.92: standing on a
     * sample means the RPM and hood angle are the ones that were actually observed to score, with no interpolation
     * error at all. Of the two interior samples, 3.46 leaves more room to retreat from a defender than 2.79 does.
     *
     * <p><b>These numbers are 581's, measured on 581's shooter.</b> They are the starting point, not this robot's
     * truth; the Field Lab's shot-map procedure replaces them, and this range must be re-derived from the new table
     * when it does.
     */
    public static ShotRangeAlign forNumbers() {
        return new ShotRangeAlign(1.42, 4.92, 3.46);
    }

    /** The trustworthy range, metres. */
    public double nearM() {
        return nearM;
    }

    public double farM() {
        return farM;
    }

    public double preferredM() {
        return preferredM;
    }

    /** Whether a distance is inside the range the shot table was measured over. */
    public boolean inRange(double distanceM) {
        return Double.isFinite(distanceM) && distanceM >= nearM && distanceM <= farM;
    }

    /**
     * Where to drive to, or {@code null} when there is nothing trustworthy to say.
     *
     * <p>Publishes its reasoning under {@code /Catalyst/Aim/Align/} either way, because "why is auto-align doing
     * nothing" is a question that gets asked in a pit and should not need a debugger.
     *
     * @param x    the fused pose, field metres
     * @param y    the fused pose, field metres
     * @param hubX the alliance's hub centre, field metres
     * @param hubY the alliance's hub centre, field metres
     * @return {@code {x, y}} to drive to, or {@code null} to leave the driver alone
     */
    public double[] target(double x, double y, double hubX, double hubY) {
        if (!(Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(hubX) && Double.isFinite(hubY))) {
            return refuse("no pose");
        }

        double dx = x - hubX;
        double dy = y - hubY;
        double d = Math.hypot(dx, dy);

        // On top of the hub there is no outward direction, so there is no radial move to make. This is the case that
        // would otherwise divide by zero and hand the drivetrain a NaN pose.
        if (d < 1e-3) {
            return refuse("on the hub: no direction to move along");
        }

        double wanted = d < nearM ? nearM : d > farM ? farM : d;
        // Outside the range, go to the distance the shot is most confident at rather than just inside the edge:
        // stopping at the boundary leaves the robot on the least-certain numbers the table has.
        if (d < nearM || d > farM) {
            wanted = preferredM;
        }

        double move = wanted - d;
        if (Math.abs(move) < DEADBAND_M) {
            return refuse(String.format("already in range at %.2f m", d));
        }

        double ux = dx / d;
        double uy = dy / d;
        double tx = hubX + ux * wanted;
        double ty = hubY + uy * wanted;

        if (!inField(tx, ty)) {
            // The wall is in the way of the radial answer. Rather than slide along the wall — which is the
            // tangential motion this class exists to avoid — take the nearest radial distance that IS in the field,
            // and if there is none, say so.
            Double reachable = nearestRadialInField(hubX, hubY, ux, uy, wanted, d);
            if (reachable == null) {
                return refuse("no in-field distance on this bearing");
            }
            wanted = reachable;
            if (Math.abs(wanted - d) < DEADBAND_M) {
                return refuse(String.format("nearest in-field distance is where we are, %.2f m", d));
            }
            tx = hubX + ux * wanted;
            ty = hubY + uy * wanted;
        }

        CatalystLog.log("Aim/Align/Active", true);
        CatalystLog.log("Aim/Align/Reason", move > 0 ? "too close, backing out" : "too far, closing in");
        CatalystLog.log("Aim/Align/DistanceM", d);
        CatalystLog.log("Aim/Align/WantedM", wanted);
        CatalystLog.log("Aim/Align/TargetX", tx);
        CatalystLog.log("Aim/Align/TargetY", ty);
        return new double[] {tx, ty};
    }

    /**
     * Walk in from the wanted distance toward the robot's own until the point is in the field.
     *
     * <p>Stepped rather than solved: the closed form is a ray-rectangle intersection, and a loop over a handful of
     * steps is easier to read and cannot produce a point outside the field through an algebra slip. It is bounded, so
     * it cannot spin.
     */
    private Double nearestRadialInField(double hubX, double hubY, double ux, double uy, double wanted, double current) {
        final int steps = 40;
        for (int i = 0; i <= steps; i++) {
            double t = wanted + (current - wanted) * ((double) i / steps);
            if (t < MIN_STANDOFF_M) {
                continue;
            }
            if (inField(hubX + ux * t, hubY + uy * t)) {
                return t;
            }
        }
        return null;
    }

    /** Whether a point is far enough inside the field walls for the robot's centre to sit there. */
    public static boolean inField(double x, double y) {
        return x >= WALL_MARGIN_M && x <= FIELD_LENGTH_M - WALL_MARGIN_M
                && y >= WALL_MARGIN_M && y <= FIELD_WIDTH_M - WALL_MARGIN_M;
    }

    private double[] refuse(String why) {
        CatalystLog.log("Aim/Align/Active", false);
        CatalystLog.log("Aim/Align/Reason", why);
        return null;
    }
}
