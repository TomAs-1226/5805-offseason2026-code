package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.field.RebuiltField;
import frc.lib.catalyst.util.MiniJson;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.LinkedHashMap;
import org.junit.jupiter.api.Test;

/**
 * The trench-out, bump-in routine, driven on paper: every path run through {@link PathFollower} by a
 * robot that cannot change speed instantly, with the robot's whole outline checked against the field at
 * every step. No HAL and no drivetrain, so it says where the plan puts the robot, not how well the real
 * one follows it.
 *
 * <p>It also draws what it checked: {@code build/autos/} gets a picture of each side and the same
 * points as PathPlanner path files, to look at before the robot ever moves.
 */
class SweepPathsTest {
    /**
     * Deployed-outline buffer from the center line in the route sims; negative is past it. The
     * centre-line rule is off at this event, and the second pass's 8.00 strip reaches ~0.3 m over.
     */
    static final double CORRIDOR_BUFFER_M = -.40;


    private static final double DT = 0.02;

    /** Over the bumpers (27 x 28.5 in frame, 3.5 in bumpers), and how far the intake reaches past the front. */
    private static final double LENGTH = 0.864;
    private static final double WIDTH = 0.902;
    private static final double INTAKE_REACH = 0.17
            + (frc.robot.deploy.Deploy.DEPLOYED_LENGTH_INCHES
                - frc.robot.deploy.Deploy.MAX_LENGTH_INCHES) * .0254;

    /** How quickly the paper robot's speed can follow what it is asked for. */
    private static final double PLANT_ACCEL = 4.0;
    private static final double PLANT_TURN_RADPS = 4.5;
    private static final double HEADING_KP = 5.0;

    private static final double W = RebuiltField.FIELD_WIDTH_Y;
    private static final double L = RebuiltField.FIELD_LENGTH_X;
    private static final double LINE_X = 4.6256321;
    private static final double TRENCH_HALF_X = 0.0254 * 47.0 / 2.0;
    private static final double BUMP_HALF_X = 0.0254 * 44.4 / 2.0;
    private static final double TRENCH_Y = 0.0254 * 48.94;
    private static final double BARRIER_Y = 0.0254 * 12.0;
    private static final double BUMP_Y = 0.0254 * 73.0;
    private static final double HUB_HALF = 0.0254 * 47.0 / 2.0;

    /** x0, y0, x1, y1 and a name: what the robot may not touch on the blue side of the field. */
    private record Box(String name, double x0, double y0, double x1, double y1) {}

    private static final List<Box> SOLID = List.of(
            new Box("outpost-side barrier", LINE_X - BUMP_HALF_X, TRENCH_Y, LINE_X + BUMP_HALF_X, TRENCH_Y + BARRIER_Y),
            new Box("depot-side barrier", LINE_X - BUMP_HALF_X, W - TRENCH_Y - BARRIER_Y, LINE_X + BUMP_HALF_X, W - TRENCH_Y),
            new Box("hub", LINE_X - HUB_HALF, W / 2 - HUB_HALF, LINE_X + HUB_HALF, W / 2 + HUB_HALF));

    /** The Fuel as it is laid out in the neutral zone: 72 in along the field by 206 in across it. */
    private static final Box FUEL = new Box("fuel", L / 2 - 0.0254 * 36, W / 2 - 0.0254 * 103, L / 2 + 0.0254 * 36, W / 2 + 0.0254 * 103);

    private record Sample(double t, double x, double y, double headingDeg, double speed) {}

    /** {@code intakeFrom}: the sample from which the intake is out; past the end if it never is. */
    private record Run(String label, List<PathPoint> points, List<Sample> samples, int intakeFrom) {
        boolean intakeOut(int sample) {
            return sample >= intakeFrom;
        }

        boolean sweeps() {
            return intakeFrom < samples.size();
        }

        double seconds() {
            return samples.get(samples.size() - 1).t();
        }
    }

    /** Drive one path: a robot whose velocity chases the follower's request at a limited rate. */
    /** Another robot hits this one: at {@code atSeconds} it is moved and turned this much, at once. */
    private record Shove(double atSeconds, double dx, double dy, double turnDeg) {}

    private static Run drive(String label, List<PathPoint> points, int intakeOutAtPoint) {
        return drive(label, points, intakeOutAtPoint, null);
    }

    private static Run drive(String label, List<PathPoint> points, int intakeOutAtPoint, Shove shove) {
        return drive(label, points, intakeOutAtPoint, shove, 0);
    }

    private static Run drive(String label, List<PathPoint> points, int intakeOutAtPoint, Shove shove,
            double firstTuckGateDelay) {
        return drive(label, points, intakeOutAtPoint, shove, firstTuckGateDelay, -1);
    }

    private static Run drive(String label, List<PathPoint> points, int intakeOutAtPoint, Shove shove,
            double firstTuckGateDelay, int shootFromPoint) {
        PathFollower follower = new PathFollower(points, PathFollower.Limits.DEFAULT);
        double x = points.get(0).x();
        double y = points.get(0).y();
        double heading = points.get(0).headingDeg();
        double vx = 0;
        double vy = 0;
        List<Sample> samples = new ArrayList<>();
        samples.add(new Sample(0, x, y, heading, 0));
        int intakeFrom = intakeOutAtPoint == 0 ? 0 : Integer.MAX_VALUE;
        int bumpEntry = AutoRoutines.bumpEntryGate(points);
        boolean shoved = false;
        double tuckGateStarted = Double.NaN;
        for (double t = DT; t < 12.0; t += DT) {
            if (shove != null && !shoved && t >= shove.atSeconds) {
                shoved = true;
                x += shove.dx;
                y += shove.dy;
                heading = Math.IEEEremainder(heading + shove.turnDeg, 360.0);
                vx = 0;
                vy = 0;
            }
            boolean tucked = firstTuckGateDelay == 0 || Double.isFinite(tuckGateStarted)
                    && t - tuckGateStarted >= firstTuckGateDelay;
            PathFollower.Output out = follower.update(x, y, heading, DT,
                    gate -> gate == bumpEntry || tucked,
                    gate -> gate != bumpEntry);
            if (firstTuckGateDelay > 0 && !Double.isFinite(tuckGateStarted) && out.holdingAtGate()) {
                tuckGateStarted = t;
            }
            if (intakeOutAtPoint >= 0 && intakeFrom == Integer.MAX_VALUE
                    && out.progressM() >= follower.distanceAt(intakeOutAtPoint)) {
                intakeFrom = samples.size();
            }
            double[] sent = shootFromPoint >= 0 && out.progressM() >= follower.distanceAt(shootFromPoint)
                    ? AutoRoutines.scoringTranslation(out.vx(), out.vy()) : new double[] {out.vx(), out.vy()};
            double dvx = sent[0] - vx;
            double dvy = sent[1] - vy;
            double dv = Math.hypot(dvx, dvy);
            double step = PLANT_ACCEL * DT;
            if (dv > step) {
                dvx *= step / dv;
                dvy *= step / dv;
            }
            vx += dvx;
            vy += dvy;
            x += vx * DT;
            y += vy * DT;
            double error = Math.IEEEremainder(out.headingDeg() - heading, 360.0);
            double turn = Math.clamp(HEADING_KP * Math.toRadians(error), -PLANT_TURN_RADPS, PLANT_TURN_RADPS);
            heading = Math.IEEEremainder(heading + Math.toDegrees(turn) * DT, 360.0);
            samples.add(new Sample(t, x, y, heading, Math.hypot(vx, vy)));
            if (out.arrived()) {
                break;
            }
        }
        return new Run(label, points, samples, intakeFrom);
    }

    private static List<Run> driveAll(boolean right, boolean deep) {
        List<List<PathPoint>> p = AutoRoutines.trenchBumpPaths(right, deep);
        int[] intakeAt = AutoRoutines.trenchBumpIntakeOutAt();
        return List.of(
                drive("Sweep 1 out", p.get(0), intakeAt[0]),
                // Both physical returns keep the intake deployed through the open bump.
                drive("Sweep 1 back", p.get(1), 0, null, 0, p.get(1).size() - 2),
                drive("Sweep 1 shooting", p.get(2), 0),
                drive("Sweep 2 out", p.get(3), intakeAt[1]),
                drive("Sweep 2 back", p.get(4), 0),
                drive("Sweep 2 shooting", p.get(5), 0));
    }

    /** The outline's corners: the bumpers, and the intake's reach past the front while it is out. */
    private static double[][] outline(Sample s, boolean intakeOut) {
        double front = LENGTH / 2 + (intakeOut ? INTAKE_REACH : 0.0);
        double back = -LENGTH / 2;
        double h = Math.toRadians(s.headingDeg());
        double[][] local = {{front, WIDTH / 2}, {front, -WIDTH / 2}, {back, -WIDTH / 2}, {back, WIDTH / 2}};
        double[][] out = new double[4][2];
        for (int i = 0; i < 4; i++) {
            out[i][0] = s.x() + local[i][0] * Math.cos(h) - local[i][1] * Math.sin(h);
            out[i][1] = s.y() + local[i][0] * Math.sin(h) + local[i][1] * Math.cos(h);
        }
        return out;
    }

    /** Whether a turned rectangle and an upright box overlap: no axis of either separates them. */
    private static boolean overlaps(double[][] quad, Box box) {
        double[][] boxCorners = {{box.x0, box.y0}, {box.x1, box.y0}, {box.x1, box.y1}, {box.x0, box.y1}};
        double[][] axes = {
            {1, 0}, {0, 1},
            {quad[1][0] - quad[0][0], quad[1][1] - quad[0][1]},
            {quad[2][0] - quad[1][0], quad[2][1] - quad[1][1]}
        };
        for (double[] axis : axes) {
            double minA = Double.MAX_VALUE, maxA = -Double.MAX_VALUE, minB = Double.MAX_VALUE, maxB = -Double.MAX_VALUE;
            for (double[] c : quad) {
                double d = c[0] * axis[0] + c[1] * axis[1];
                minA = Math.min(minA, d);
                maxA = Math.max(maxA, d);
            }
            for (double[] c : boxCorners) {
                double d = c[0] * axis[0] + c[1] * axis[1];
                minB = Math.min(minB, d);
                maxB = Math.max(maxB, d);
            }
            if (maxA < minB || maxB < minA) {
                return false;
            }
        }
        return true;
    }

    private static void checkClear(boolean right, boolean deep) {
        for (Run run : driveAll(right, deep)) {
            assertArrivesAndTouchesNothing(run, 7.0, deep);
        }
        List<List<PathPoint>> p = AutoRoutines.trenchBumpPaths(right, deep);
        assertArrivesAndTouchesNothing(
                drive("Sweep 2 out through trench", p.get(6), AutoRoutines.trenchBumpIntakeOutAt()[2]), 7.0, deep);
    }

    private static void assertArrivesAndTouchesNothing(Run run, double withinSeconds) {
        assertArrivesAndTouchesNothing(run, withinSeconds, false);
    }

    /**
     * The run ends at its last point in time, and at every step the outline is clear and square where it
     * must be. A shallow run keeps every corner our side of the centre line; a deep one keeps the
     * robot's centre our side of it, which is as far as "crosses over a little" goes.
     */
    private static void assertArrivesAndTouchesNothing(Run run, double withinSeconds, boolean deep) {
        Sample end = run.samples.get(run.samples.size() - 1);
        PathPoint goal = run.points.get(run.points.size() - 1);
        assertEquals(goal.x(), end.x(), 0.08, run.label + " ends at its last point (x)");
        assertEquals(goal.y(), end.y(), 0.08, run.label + " ends at its last point (y)");
        assertTrue(run.seconds() < withinSeconds, run.label + " is inside its timeout: " + run.seconds()
                + ", ended=" + end + ", goal=" + goal);
        for (int k = 0; k < run.samples.size(); k++) {
            Sample s = run.samples.get(k);
            double[][] quad = outline(s, run.intakeOut(k));
            for (double[] c : quad) {
                assertTrue(c[0] > 0.03 && c[0] < L - 0.03 && c[1] > 0.03 && c[1] < W - 0.03,
                        String.format("%s leaves the field at t=%.2f (%.2f, %.2f)", run.label, s.t(), c[0], c[1]));
            }
            if (deep) {
                // A deep sweep crosses the centre line, where the other alliance's robots are: by the
                // time any of it is over, it has finished turning onto the sweep's heading.
                boolean over = false;
                for (double[] c : quad) {
                    over |= c[0] > L / 2;
                }
                if (over && run.label.contains("out")) {
                    double sweepHeading = run.points.get(run.points.size() - 1).headingDeg();
                    double off = Math.abs(Math.IEEEremainder(s.headingDeg() - sweepHeading, 360.0));
                    assertTrue(off < 8.0, String.format(
                            "%s is still turning over the centre line at t=%.2f: heading %.0f, the sweep's is %.0f",
                            run.label, s.t(), s.headingDeg(), sweepHeading));
                }
            } else {
                for (double[] c : quad) {
                    // G403 (nothing over the centre line in auto) is off at this event: the bound
                    // is the deep second pass's, CORRIDOR_BUFFER_M past the line.
                    assertTrue(c[0] < L / 2 - CORRIDOR_BUFFER_M, String.format(
                            "%s is past its centre-line bound at t=%.2f: a corner at x=%.6f (bound %.6f), pose=%s",
                            run.label, s.t(), c[0], L / 2 - CORRIDOR_BUFFER_M, s));
                }
            }
            for (Box box : SOLID) {
                Box grown = new Box(box.name, box.x0 - 0.04, box.y0 - 0.04, box.x1 + 0.04, box.y1 + 0.04);
                assertTrue(!overlaps(quad, grown),
                        String.format("%s touches the %s at t=%.2f, centre (%.2f, %.2f) heading %.0f",
                                run.label, box.name, s.t(), s.x(), s.y(), s.headingDeg()));
            }
            boolean underTrench = Math.abs(s.x() - LINE_X) < TRENCH_HALF_X + LENGTH / 2
                    && (s.y() < TRENCH_Y || s.y() > W - TRENCH_Y);
            if (underTrench) {
                double offSquare = Math.abs(Math.IEEEremainder(s.headingDeg(), 90.0));
                assertTrue(offSquare < 4.0, String.format(
                        "%s is turning under the trench at t=%.2f: heading %.1f", run.label, s.t(), s.headingDeg()));
            }
            // An open bump crossing may be sideways or oblique. The complete deployed
            // rectangle is already checked against the hub/barriers above; no square-yaw
            // assumption can substitute for that footprint check.
            if (Math.abs(s.x() - LINE_X) < BUMP_HALF_X && !underTrench) {
                assertTrue(s.speed() <= AutoRoutines.BUMP_SPEED + 0.10,
                        run.label + " exceeds the bounded ramp traversal cap: " + s.speed());
            }
        }
    }

    // ------------------------------------------------------------------ knocked off the path

    @Test
    void shovedInTheFuelItComesBackAndFinishesTheSweep() {
        List<PathPoint> out = AutoRoutines.trenchBumpPaths(false, false).get(0);
        Run clean = drive("Sweep 1 out", out, 1);
        // Hit from the far side halfway down the lane: knocked nearly a metre toward our wall and spun 25 degrees.
        Run hit = drive("Sweep 1 out, shoved in the Fuel", out, 1, new Shove(2.2, -0.9, 0.3, 25));
        assertArrivesAndTouchesNothing(hit, 7.0);
        assertTrue(hit.seconds() - clean.seconds() < 2.0,
                "a shove costs the distance it was shoved, not the sweep: " + (hit.seconds() - clean.seconds()) + " s");
    }

    @Test
    void shovedTowardTheBarrierBeforeTheBumpItCorrectsPositionWithIntakeDeployed() {
        List<PathPoint> back = AutoRoutines.trenchBumpPaths(false, false).get(1);
        // Knocked 0.7 m toward the trench side and turned, on its way to the bump: in front of the
        // barrier, where coming straight back onto the path would cross the bump's corner at an angle.
        Run hit = drive("Sweep 1 back, shoved before the bump", back, 0, new Shove(0.5, 0.0, 0.7, 30));
        assertArrivesAndTouchesNothing(hit, 7.0);
    }

    @Test
    void shovedAtSecondDepartureItRecoversBeforeTheFuelStrip() {
        List<PathPoint> out = AutoRoutines.trenchBumpPaths(false, false).get(3);
        int intakeAt = AutoRoutines.trenchBumpIntakeOutAt()[1];
        // Knocked off the trench's line as it sets off from in front of the mouth.
        Run clean = drive("Sweep 2 out", out, intakeAt);
        double when = 0.1;
        for (Shove shove : List.of(
                new Shove(when, 0.15, -0.40, 20), new Shove(when, 0.10, 0.08, -20), new Shove(when, -0.5, -0.6, 40))) {
            Run hit = drive("Sweep 2 out, shoved at departure " + shove, out, intakeAt, shove);
            assertArrivesAndTouchesNothing(hit, 9.0);
        }
    }

    @Test
    void aBlockedRobotBacksOffAndTriesAgain() {
        AutoRoutines.Unstick unstick = new AutoRoutines.Unstick();
        unstick.reset();
        // Asked for 2 m/s along +x and going nowhere.
        double[] sent = {2.0, 0.0};
        double t = 0;
        for (; t < 0.55; t += DT) {
            sent = unstick.adjust(2.0, 0.0, 5.0, 5.0, t, false);
        }
        assertEquals(2.0, sent[0], 1e-9, "half a second is not yet blocked: it keeps pushing");
        for (; t < 0.8; t += DT) {
            sent = unstick.adjust(2.0, 0.0, 5.0, 5.0, t, false);
        }
        assertTrue(sent[0] < 0, "blocked: it backs off the way it came, got " + sent[0]);
        assertEquals(1, unstick.timesBlocked());
        for (; t < 1.5; t += DT) {
            sent = unstick.adjust(2.0, 0.0, 5.0 - 0.3, 5.0, t, false);
        }
        assertEquals(2.0, sent[0], 1e-9, "and then goes again");
        // Standing still on purpose, at a gate, is not being blocked.
        unstick.reset();
        for (t = 0; t < 2.0; t += DT) {
            sent = unstick.adjust(1.5, 0.0, 5.0, 5.0, t, true);
        }
        assertEquals(1.5, sent[0], 1e-9);
        assertEquals(1, unstick.timesBlocked());
    }

    @Test
    void aSlowForwardClimbDoesNotTriggerBackingOff() {
        var unstick = new AutoRoutines.Unstick();
        for (double t = 0; t < 3; t += DT) {
            double[] sent = unstick.adjust(1.8, 0, 5 + .06 * t, 5, t, false);
            assertEquals(1.8, sent[0], 1e-9);
        }
        assertEquals(0, unstick.timesBlocked());
    }

    @Test
    void lateralMotionDoesNotHideBeingBlockedInTheForwardDirection() {
        var unstick = new AutoRoutines.Unstick();
        double[] sent = null;
        for (double t = 0; t < .8; t += DT) {
            sent = unstick.adjust(2, 0, 5, 5 + .4 * t, t, false);
        }
        assertTrue(sent[0] < 0);
        assertEquals(1, unstick.timesBlocked());
    }

    @Test
    void enteringACrossingCancelsBackoffAndNeverReversesWhileBlockedThere() {
        var unstick = new AutoRoutines.Unstick();
        for (double t = 0; t < .8; t += DT) {
            unstick.adjust(1.8, 0, 5, 5, t, false);
        }
        assertTrue(unstick.backingOff());
        for (double t = .8; t < 3; t += DT) {
            assertEquals(1.8, unstick.adjust(1.8, 0, 5, 5, t, false, true)[0], 1e-9);
            assertTrue(!unstick.backingOff());
        }
        assertEquals(1, unstick.timesBlocked(), "crossing protection must not generate repeated reversals");
    }

    @Test
    void theSecondSweepReservesItsCompleteCycleAndRetainsTheTrenchGateInBothBranches() {
        List<RoutineStep> steps = AutoRoutines.trenchBumpSteps(false, false);
        RoutineStep.OnlyIfBefore second = steps.stream()
                .filter(RoutineStep.OnlyIfBefore.class::isInstance).map(RoutineStep.OnlyIfBefore.class::cast)
                .findFirst().orElseThrow();
        assertEquals(AutoRoutines.AUTO_DEADLINE_S - AutoRoutines.SWEEP_2_RESERVE_S,
                second.beforeSeconds(), 1e-9, "admission reserves the full shortened second cycle");
        RoutineStep.DrivePathEither out = second.steps().stream()
                .filter(RoutineStep.DrivePathEither.class::isInstance).map(RoutineStep.DrivePathEither.class::cast)
                .findFirst().orElseThrow();
        boolean trenchIsGated = out.whenPoseIsFresh().bluePoints().stream().anyMatch(p -> p.gateM() > 0 && p.gateM() <= 0.15);
        assertTrue(trenchIsGated, "the second trench departure retains its full-tuck and heading gate");
        PathPoint a = out.whenPoseIsFresh().bluePoints().get(out.whenPoseIsFresh().bluePoints().size() - 1);
        PathPoint b = out.otherwise().bluePoints().get(out.otherwise().bluePoints().size() - 1);
        assertEquals(a.x(), b.x(), 1e-9, "both ways out end at the same place");
        assertEquals(a.y(), b.y(), 1e-9);
    }

    @Test
    void theLeftRoutineTouchesNothingAndStaysSquareWhereItMust() {
        checkClear(false, false);
        checkClear(false, true);
    }

    @Test
    void theRightRoutineTouchesNothingAndStaysSquareWhereItMust() {
        checkClear(true, false);
        checkClear(true, true);
    }

    @Test
    void theRightRoutineIsTheLeftOneReflected() {
        for (boolean deep : new boolean[] {false, true}) {
            theRightIsTheLeftReflected(deep);
        }
    }

    private static void theRightIsTheLeftReflected(boolean deep) {
        List<List<PathPoint>> left = AutoRoutines.trenchBumpPaths(false, deep);
        List<List<PathPoint>> right = AutoRoutines.trenchBumpPaths(true, deep);
        for (int i = 0; i < left.size(); i++) {
            for (int j = 0; j < left.get(i).size(); j++) {
                PathPoint a = left.get(i).get(j);
                PathPoint b = right.get(i).get(j);
                assertEquals(a.x(), b.x(), 1e-9);
                assertEquals(W - a.y(), b.y(), 1e-9);
                assertEquals(-a.headingDeg(), b.headingDeg(), 1e-9);
            }
        }
    }

    @Test
    void eachPathStartsWhereTheOneBeforeItEnded() {
        AutoRoutines.Routine[] routines = {
            AutoRoutines.Routine.LEFT_DEEP, AutoRoutines.Routine.LEFT_DEEP,
            AutoRoutines.Routine.RIGHT_DEEP, AutoRoutines.Routine.RIGHT_DEEP};
        for (int r = 0; r < routines.length; r++) {
            List<List<PathPoint>> p = AutoRoutines.trenchBumpPaths(r >= 2, r % 2 == 1);
            // Out, back, out again, back again: each begins where the last ended. The fifth path is the
            // second sweep's other way out, and begins where the third does.
            for (int i = 1; i < 6; i++) {
                PathPoint end = p.get(i - 1).get(p.get(i - 1).size() - 1);
                PathPoint start = p.get(i).get(0);
                assertEquals(end.x(), start.x(), 1e-9);
                assertEquals(end.y(), start.y(), 1e-9);
                assertEquals(0.0, Math.IEEEremainder(end.headingDeg() - start.headingDeg(), 360.0), 1e-9);
            }
            assertEquals(p.get(3).get(0).x(), p.get(6).get(0).x(), 1e-9, "both ways out for the second sweep start where the shot ended");
            assertEquals(p.get(3).get(0).y(), p.get(6).get(0).y(), 1e-9);
            PathPoint first = p.get(0).get(0);
            var start = routines[r].startBlue;
            assertEquals(start.getX(), first.x(), 1e-9);
            assertEquals(start.getY(), first.y(), 1e-9);
            assertEquals(0.0, Math.IEEEremainder(start.getRotation().getDegrees() - first.headingDeg(), 360.0), 1e-9);
        }
    }

    @Test
    void eachSweepRunsThroughTheFuel() {
        for (boolean deep : new boolean[] {false, true}) {
            eachSweepRunsThroughTheFuel(deep);
        }
    }

    @Test
    void firstCollectionMouthGoesDeeperAndSecondRetainsItsValidatedStrip() {
        double front = LENGTH / 2 + INTAKE_REACH;
        double oldShallowMouthX = 7.52 + front * Math.cos(Math.toRadians(-105));
        for (boolean right : new boolean[] {false, true}) {
            for (boolean deep : new boolean[] {false, true}) {
                var paths = AutoRoutines.trenchBumpPaths(right, deep);
                // The second pass is a collecting U after the trench; its depth is checked with the U.
                for (int leg : new int[] {0}) {
                    var points = paths.get(leg);
                    // The last three points are the far mouth, the straight entry and strip end.
                    var far = points.get(points.size() - 3);
                    double mouthX = far.x() + front * Math.cos(Math.toRadians(far.headingDeg()));
                    if (deep) {
                        assertEquals(7.35, far.x(), 1e-9);
                        assertEquals(right ? 90 : -90, far.headingDeg(), 1e-9);
                        assertEquals(7.35, mouthX, 1e-9,
                                "centerward hunt retains the square intake mouth at the new depth");
                    } else {
                        assertTrue(mouthX - oldShallowMouthX >= .20,
                                "actual mouth depth, not just path length, must increase");
                        for (int i = points.size() - 3; i < points.size(); i++) {
                            var point = points.get(i);
                            double centerX = point.x()
                                    + front * Math.cos(Math.toRadians(point.headingDeg()));
                            assertEquals(mouthX, centerX, 1e-9,
                                    "both collection strips retain depth instead of drifting out of Fuel");
                            assertTrue(centerX > FUEL.x0 + .20 && centerX < FUEL.x1);
                        }
                    }
                }
            }
        }
    }

    @Test
    void theFullDeepStripStaysForwardOfItsFirstAlignmentGate() {
        for (boolean right : new boolean[] {false, true}) {
            List<PathPoint> points = AutoRoutines.trenchBumpPaths(right, true).get(0);
            PathPoint gate = points.get(2);
            PathPoint before = points.get(1);
            double dx = gate.x() - before.x();
            double dy = gate.y() - before.y();
            double length = Math.hypot(dx, dy);
            for (int i = 3; i < points.size(); i++) {
                PathPoint point = points.get(i);
                double beyond = ((point.x() - gate.x()) * dx + (point.y() - gate.y()) * dy) / length;
                assertTrue(beyond > .15, "the full 2 m deep strip must not rearm its first entry gate: " + beyond);
            }
        }
    }

    @Test
    void theSecondFuelStripNeverReturnsBehindItsAlignmentGate() {
        for (boolean right : new boolean[] {false, true}) {
            for (boolean deep : new boolean[] {false, true}) {
                List<PathPoint> points = AutoRoutines.trenchBumpPaths(right, deep).get(3);
                // The follower rearms a cleared gate when the robot returns behind its incoming
                // entry plane. Every later vertex - including the U that swings back homeward -
                // must stay forward of each gate's plane; checking all vertices checks the legs too.
                int gates = 0;
                for (int gateIndex = 1; gateIndex < points.size(); gateIndex++) {
                    PathPoint gate = points.get(gateIndex);
                    if (gate.gateM() <= 0) continue;
                    gates++;
                    PathPoint before = points.get(gateIndex - 1);
                    double dx = gate.x() - before.x();
                    double dy = gate.y() - before.y();
                    double length = Math.hypot(dx, dy);
                    for (int i = gateIndex + 1; i < points.size(); i++) {
                        PathPoint point = points.get(i);
                        double beyond = ((point.x() - gate.x()) * dx + (point.y() - gate.y()) * dy) / length;
                        assertTrue(beyond > .15,
                                "the later Fuel collection must retain margin beyond the gate entry plane: " + beyond);
                    }
                }
                assertTrue(gates > 0, "the trench entry gate remains");
            }
        }
    }

    @Test
    void traversalPaceIncreasesWithoutFasterShallowTurnInOrBrakingOnTheRamp() {
        List<List<PathPoint>> shallow = AutoRoutines.trenchBumpPaths(false, false);
        List<List<PathPoint>> deep = AutoRoutines.trenchBumpPaths(false, true);
        assertEquals(4.0, shallow.get(0).get(1).maxSpeedMps(), 1e-9);
        assertEquals(2.2, shallow.get(0).get(2).maxSpeedMps(), 1e-9);
        assertEquals(2.6, shallow.get(0).get(3).maxSpeedMps(), 1e-9);
        assertEquals(2.6, shallow.get(0).get(4).maxSpeedMps(), 1e-9);
        assertEquals(.50, Math.hypot(shallow.get(0).get(4).x() - shallow.get(0).get(3).x(),
                shallow.get(0).get(4).y() - shallow.get(0).get(3).y()), 1e-9);
        assertEquals(deep.get(3), shallow.get(3), "both variants share the deep second pass");
        assertEquals(2.2, deep.get(0).get(2).maxSpeedMps(), 1e-9);
        assertEquals(2.2, deep.get(0).get(3).maxSpeedMps(), 1e-9);
        var deepFirst = deep.get(0);
        int deepFar = deepFirst.size() - 3;
        assertEquals(2.2, deepFirst.get(deepFar - 1).maxSpeedMps(), 1e-9);
        assertEquals(deepFirst.get(deepFar).x() - .55, deepFirst.get(deepFar - 1).x(), 1e-9,
                "retain the original direct gated approach without a skippable intermediate corner");
        assertEquals(2.6, deepFirst.get(deepFar + 1).maxSpeedMps(), 1e-9);
        assertEquals(2.6, deep.get(3).get(4).maxSpeedMps(), 1e-9,
                "the second pass's corners brake before the strip, as the first pass's do");
        assertEquals(2.4, deep.get(3).get(5).maxSpeedMps(), 1e-9);
        assertEquals(.50, Math.hypot(deepFirst.get(deepFar + 1).x() - deepFirst.get(deepFar).x(),
                deepFirst.get(deepFar + 1).y() - deepFirst.get(deepFar).y()), 1e-9);
        for (List<List<PathPoint>> paths : List.of(shallow, deep)) {
            List<PathPoint> firstOut = paths.get(0);
            assertEquals(3.6, firstOut.get(firstOut.size() - 1).maxSpeedMps(), 1e-9);
            // The second collection U flows straight into its return at the U's own pace.
            List<PathPoint> secondOut = paths.get(3);
            assertEquals(2.0, secondOut.get(secondOut.size() - 1).maxSpeedMps(), 1e-9);
            List<PathPoint> back = paths.get(1);
            double stopX = back.get(back.size() - 1).x();
            double brakeStartsX = stopX + AutoRoutines.BUMP_SPEED * AutoRoutines.BUMP_SPEED
                    / (2 * PathFollower.Limits.DEFAULT.decelMps2());
            assertTrue(brakeStartsX + LENGTH / 2 < LINE_X - BUMP_HALF_X - .01,
                    "the whole square chassis must clear the ramp before planned stopping deceleration");
        }
    }

    private static void eachSweepRunsThroughTheFuel(boolean deep) {
        for (Run run : driveAll(false, deep)) {
            if (!run.sweeps() || !run.label.contains("out")) {
                continue;
            }
            double inFuel = 0;
            for (int i = Math.max(1, run.intakeFrom); i < run.samples.size(); i++) {
                Sample s = run.samples.get(i);
                // The intake's mouth is the robot's front edge: it is in the Fuel when either end of it is.
                double[][] q = outline(s, true);
                boolean in = false;
                for (double[] c : new double[][] {q[0], q[1]}) {
                    in |= c[0] > FUEL.x0 && c[0] < FUEL.x1 && c[1] > FUEL.y0 && c[1] < FUEL.y1;
                }
                if (in) {
                    inFuel += s.speed() * DT;
                }
            }
            assertTrue(inFuel > 1.0, run.label + " sweeps " + inFuel + " m of the Fuel");
        }
    }

    @Test
    void bothPhysicalReturnsContainARealMovingVolleyAfterFullClearance() {
        for (boolean right : new boolean[] {false, true}) {
            for (boolean deep : new boolean[] {false, true}) {
                var paths = AutoRoutines.trenchBumpPaths(right, deep);
                for (int leg : new int[] {1, 4}) {
                    var points = paths.get(leg);
                    var start = points.get(points.size() - 2);
                    var end = points.get(points.size() - 1);
                    // The first return's stretch now begins at x 2.70 and arrives at speed.
                    assertTrue(Math.hypot(start.x() - end.x(), start.y() - end.y()) >= (leg == 1 ? .60 : 1.25) - 1e-9);
                    var run = drive("moving return", points, 0, null, 0, points.size() - 2);
                    double firstMovingAt = run.samples.stream().filter(s -> s.x <= start.x())
                            .findFirst().orElseThrow().t;
                    double movingSeconds = run.seconds() - firstMovingAt;
                    double finish = AutoRoutines.trenchBumpShotFinishSeconds(leg == 1 ? 0 : 1, deep);
                    System.out.printf("[moving volley right=%s deep=%s leg=%d] moving %.2f finish %.2f total %.2f%n",
                            right, deep, leg, movingSeconds, finish, movingSeconds + finish);
                    assertTrue(movingSeconds > 0, "the physical return must actually move while shooting");
                    assertTrue(movingSeconds + finish >= 1.5,
                            "incoming momentum can shorten movement; the bounded finish must preserve the combined opportunity: "
                                    + movingSeconds + " + " + finish);
                }
            }
        }
    }

    @Test
    void onePassCurrentFirstRouteHasNoBumpTuckWaitAndRetainsDeadlineMargin() {
        for (boolean right : new boolean[] {false, true}) {
            for (boolean deep : new boolean[] {false, true}) {
                var paths = AutoRoutines.trenchBumpPaths(right, deep);
                double total = drive("one-pass out", paths.get(0), 1).seconds()
                        + drive("one-pass moving return", paths.get(1), 0, null, 2.76,
                                paths.get(1).size() - 2).seconds() + 3.25;
                assertTrue(total < 19.0, "one pass retains a full second of time margin: " + total);
            }
        }
    }

    @Test
    void disruptorArcStaysTuckedClearSquareAndOnOurHalfForBothAlliances() {
        for (boolean right : new boolean[] {false, true}) {
        for (boolean red : new boolean[] {false, true}) {
        for (boolean shoved : new boolean[] {false, true}) {
            var authored = AutoRoutines.disruptorPath(right);
            var points = red ? authored.stream().map(AutoRoutines::flipped).toList() : authored;
            Run world = drive("Disruptor bumper curve right=" + right + " red=" + red + " shoved=" + shoved,
                    points, -1, shoved ? new Shove(3.0, red ? -.10 : .10, 0, 0) : null);
            Run checked = red ? new Run(world.label(), authored, world.samples().stream()
                    .map(s -> new Sample(s.t(), L - s.x(), W - s.y(),
                            Math.IEEEremainder(s.headingDeg() - 180, 360), s.speed())).toList(),
                    Integer.MAX_VALUE) : world;
            assertArrivesAndTouchesNothing(checked, 12.0, false);
            assertTrue(checked.samples().stream().mapToDouble(Sample::x).max().orElseThrow() >= 7.55,
                    "the bumper sweep must actually travel farther toward midfield than the old x7.40 strip");
            assertTrue(!checked.sweeps(), "intake is tucked for the whole bumper-only arc");
            double bodyContactDistance = 0;
            for (Sample sample : checked.samples()) {
                double[][] body = outline(sample, false);
                if (overlaps(body, FUEL)) bodyContactDistance += sample.speed() * DT;
                for (Box box : SOLID) {
                    Box opposite = new Box("opposite " + box.name(), L - box.x1() - .04,
                            W - box.y1() - .04, L - box.x0() + .04, W - box.y0() + .04);
                    assertTrue(!overlaps(body, opposite), "the arc clears the other alliance's structures too");
                }
            }
            assertTrue(bodyContactDistance > 2.0,
                    "a useful length of the bumper arc actually intersects loose Fuel: " + bodyContactDistance);
        }
        }
        }
    }

    @Test
    void disruptorFirstGateIsEnteredInTheSameDirectionAsItsCrossing() {
        var points = AutoRoutines.disruptorPath();
        int gateIndex = 0;
        while (points.get(gateIndex).gateM() == 0) gateIndex++;
        var before = points.get(gateIndex - 1);
        var gate = points.get(gateIndex);
        assertTrue(before.x() < gate.x(), "the curve approaches the alignment gate toward midfield");
        double dx = gate.x() - before.x();
        double dy = gate.y() - before.y();
        for (int i = gateIndex + 1; i < points.size(); i++) {
            var after = points.get(i);
            double beyond = ((after.x() - gate.x()) * dx + (after.y() - gate.y()) * dy)
                    / Math.hypot(dx, dy);
            assertTrue(beyond > .15, "the authored crossing must not rearm its own entry gate");
        }
    }

    @Test
    void unavailableTuckSensorDoesNotDelayEitherPassOrConsumeItsReserve() {
        for (boolean right : new boolean[] {false, true}) {
            for (boolean deep : new boolean[] {false, true}) {
                for (boolean red : new boolean[] {false, true}) {
                    var authored = AutoRoutines.trenchBumpPaths(right, deep);
                    var paths = red ? authored.stream()
                            .map(points -> points.stream().map(AutoRoutines::flipped).toList()).toList() : authored;
                    double firstTravel = drive("first out", paths.get(0), 1).seconds()
                            + drive("first return with unavailable tuck", paths.get(1), 0, null, 2.76,
                                    paths.get(1).size() - 2).seconds()
                            + drive("first shot marker", paths.get(2), 0).seconds();
                    double first = firstTravel + AutoRoutines.firstVolleyFinishSeconds(firstTravel);
                    double second = drive("second out", paths.get(3), AutoRoutines.trenchBumpIntakeOutAt()[1]).seconds()
                            + drive("second return", paths.get(4), 0).seconds()
                            + drive("second shot marker", paths.get(5), 0).seconds()
                            + AutoRoutines.trenchBumpShotFinishSeconds(1, deep);
                    System.out.printf("[deployed crossing right=%s deep=%s red=%s] first %.2f second %.2f finish %.2f%n",
                            right, deep, red, first, second, first + second);
                    var steps = AutoRoutines.trenchBumpSteps(right, deep);
                    var admission = (RoutineStep.OnlyIfBefore) steps.get(steps.size() - 1);
                    assertTrue(second <= AutoRoutines.SWEEP_2_RESERVE_S, "complete second cycle must fit its reserve");
                    boolean admitted = first < admission.beforeSeconds();
                    System.out.printf("[deployed crossing] second admitted=%s%n", admitted);
                    assertTrue(admitted, "an unavailable tuck sensor must not delay admission of the second");
                    assertTrue(first + second < AutoRoutines.AUTO_DEADLINE_S,
                            "both passes must fit before the actual abort");
                }
            }
        }
    }

    @Test
    void trenchSecondDepartureKeepsItsTuckedThenDeployedBodyClearAfterShoves() {
        AutoRoutines.centerStart(false);
        assertEquals(3, AutoRoutines.trenchBumpIntakeOutAt()[1]);
        assertEquals(3, AutoRoutines.trenchBumpIntakeOutAt()[2]);
        for (boolean deep : new boolean[] {false, true}) {
            var left = AutoRoutines.trenchBumpPaths(false, deep).get(3);
            assertEquals(22, left.size());
            // Home-side lead-in: square before the post, and slow enough not to carry into the wall.
            assertEquals(2.60, left.get(1).x(), 1e-9);
            assertEquals(7.45, left.get(1).y(), 1e-9);
            assertEquals(-90, left.get(1).headingDeg(), 1e-9);
            assertTrue(left.get(1).maxSpeedMps() <= 1.6, "faster lead-in overshoots the lane toward the wall");
            assertEquals(3.30, left.get(2).x(), 1e-9);
            assertEquals(7.45, left.get(2).y(), 1e-9);
            assertEquals(-90, left.get(2).headingDeg(), 1e-9);
            assertTrue(left.get(2).gateM() > 0 && left.get(2).gateM() <= .15);
            assertEquals(5.75, left.get(3).x(), 1e-9, "whole chassis clears trench before deploying");
            for (boolean right : new boolean[] {false, true}) {
                var blue = right ? AutoRoutines.mirrored(left) : left;
                for (boolean red : new boolean[] {false, true}) {
                    var world = red ? blue.stream().map(AutoRoutines::flipped).toList() : blue;
                    for (Shove shove : new Shove[] {null,
                            new Shove(.10, .15, -.40, 20), new Shove(.10, .10, .08, -20),
                            new Shove(.10, -.50, -.60, 40)}) {
                        Run run = drive("trench second departure", world, 3, shove, 0);
                        var canonical = red ? new Run(run.label(), blue, run.samples().stream()
                                .map(a -> new Sample(a.t(), L - a.x(), W - a.y(),
                                        Math.IEEEremainder(a.headingDeg() + 180, 360), a.speed())).toList(), run.intakeFrom()) : run;
                        assertArrivesAndTouchesNothing(canonical, 7, deep);
                        double fuelContact = 0;
                        for (int sample = 0; sample < canonical.samples().size(); sample++) {
                            Sample a = canonical.samples().get(sample);
                            double[][] quad = outline(a, sample >= canonical.intakeFrom());
                            for (double[] c : quad) assertTrue(
                                    L / 2 - CORRIDOR_BUFFER_M - c[0] >= .02,
                                    "retain extra tracking margin inside the unchanged boundary: " + a);
                            boolean mouthInFuel = false;
                            for (int i = 0; i < 2; i++) mouthInFuel |= quad[i][0] > FUEL.x0 && quad[i][0] < FUEL.x1
                                    && quad[i][1] > FUEL.y0 && quad[i][1] < FUEL.y1;
                            if (mouthInFuel) fuelContact += a.speed() * DT;
                        }
                        assertTrue(fuelContact > 1, "the flowing approach still sweeps placed Fuel: " + fuelContact);
                    }
                }
            }
        }
    }

    @Test
    void bothBumpReturnsKeepDeployedFootprintWithoutATuckWait() {
        for (boolean right : new boolean[] {false, true}) {
            for (boolean deep : new boolean[] {false, true}) {
                for (boolean red : new boolean[] {false, true}) {
                    var blue = AutoRoutines.trenchBumpPaths(right, deep);
                    var paths = red ? blue.stream().map(p -> p.stream()
                            .map(AutoRoutines::flipped).toList()).toList() : blue;
                    for (int leg : new int[] {1, 4}) {
                        var points = paths.get(leg);
                        int shot = leg == 1 ? points.size() - 2 : -1;
                        Run available = drive("deployed leg " + leg, points, 0, null, 0, shot);
                        Run unavailable = drive("deployed leg " + leg, points, 0, null, 1000, shot);
                        assertEquals(available.seconds(), unavailable.seconds(), 1e-9,
                                "open bump never waits for a tuck confirmation");
                        assertEquals(0, unavailable.intakeFrom(), "deployed from departure");
                        Run canonical = red ? new Run(unavailable.label(), blue.get(leg),
                                unavailable.samples().stream().map(s -> new Sample(s.t(),
                                        L - s.x(), W - s.y(), Math.IEEEremainder(s.headingDeg() + 180, 360),
                                        s.speed())).toList(), 0) : unavailable;
                        assertArrivesAndTouchesNothing(canonical, 7, deep);
                        var crossing = BumpTraversal.find(blue.get(leg));
                        assertTrue(crossing != null, "each physical bump crossing is detected");
                        double expected = blue.get(leg).get(0).headingDeg();
                        assertEquals(0, Math.IEEEremainder(crossing.headingDeg() - expected, 360), 1e-9,
                                "retain collection/shot yaw through the open bump");
                    }
                }
            }
        }
    }

    @Test
    void trenchPreloadStartsOutsideTheHoodZoneAndTurnsOntoTheHubClearOfWallAndBarrier() {
        for (boolean right : new boolean[] {false, true}) {
            double y = right ? W - AutoRoutines.PRELOAD_LANE_Y : AutoRoutines.PRELOAD_LANE_Y;
            double x = AutoRoutines.PRELOAD_START_X;
            assertFalse(RebuiltField.inTrench(new org.wpilib.math.geometry.Translation2d(x, y)),
                    "the hood may rise for the preload only outside the trench zone");
            assertEquals(3.978, x + WIDTH / 2, .002, "outer bumper on the starting line");
            double start = right ? -AutoRoutines.PRELOAD_START_DEG : AutoRoutines.PRELOAD_START_DEG;
            double blueY = AutoRoutines.PRELOAD_LANE_Y;
            double shot = AutoRoutines.shotHeadingDeg(x, blueY);
            double aim = right ? -shot : shot;
            System.out.printf("[preload] right=%s start (%.3f, %.3f) heading %.1f -> %.1f, %.3f m from the hub%n",
                    right, x, y, start, aim, Math.hypot(LINE_X - x, W / 2 - y));
            // Every heading the turn onto the hub passes through: the tucked outline stays inside the field
            // and off the barrier beside the trench.
            for (int k = 0; k <= 20; k++) {
                double h = start + (aim - start) * k / 20.0;
                double[][] quad = outline(new Sample(0, x, y, h, 0), false);
                for (double[] c : quad) {
                    assertTrue(c[1] > 0.03 && c[1] < W - 0.03, "turning onto the hub meets the guardrail at " + h);
                }
                for (Box box : SOLID) assertFalse(overlaps(quad, box), "turning onto the hub meets the " + box.name());
            }
        }
    }

    @Test
    void trenchPreloadDrivesItsOneDeepPassToTheCentreClearOnBothSidesAndAlliances() {
        AutoRoutines.centerStart(false);
        for (boolean right : new boolean[] {false, true}) {
            for (boolean red : new boolean[] {false, true}) {
                var blue = AutoRoutines.preloadPaths(right);
                var paths = red ? blue.stream().map(p -> p.stream().map(AutoRoutines::flipped).toList()).toList() : blue;
                List<Run> runs = List.of(
                        drive("preload pass out", paths.get(0), AutoRoutines.PRELOAD_INTAKE_OUT_AT),
                        drive("preload return", paths.get(1), 0),
                        drive("preload to centre", paths.get(2), -1));
                double clock = 0;
                for (int leg = 0; leg < runs.size(); leg++) {
                    Run run = runs.get(leg);
                    Run canonical = red ? new Run(run.label(), blue.get(leg), run.samples().stream()
                            .map(a -> new Sample(a.t(), L - a.x(), W - a.y(),
                                    Math.IEEEremainder(a.headingDeg() + 180, 360), a.speed())).toList(), run.intakeFrom()) : run;
                    assertArrivesAndTouchesNothing(canonical, 7, true);
                    clock += run.seconds();
                    double fuel = 0;
                    for (int i = 0; i < canonical.samples().size(); i++) {
                        Sample a = canonical.samples().get(i);
                        double[][] q = outline(a, canonical.intakeOut(i));
                        boolean in = false;
                        for (double[] c : new double[][] {q[0], q[1]}) {
                            in |= c[0] > FUEL.x0 && c[0] < FUEL.x1 && c[1] > FUEL.y0 && c[1] < FUEL.y1;
                        }
                        if (in && canonical.intakeOut(i)) fuel += a.speed() * DT;
                    }
                    System.out.printf("[preload right=%s red=%s] %-18s %.2f s, done at %.2f s driving, intake-in-Fuel %.2f m%n",
                            right, red, run.label(), run.seconds(), clock, fuel);
                    if (leg == 0) assertTrue(fuel > 1.5, "the one pass sweeps the Fuel: " + fuel);
                }
                // Driving plus the preload's and the central volley's bounded windows fits inside auto.
                double planned = clock + AutoRoutines.PRELOAD_MAX_S + 3.25;
                System.out.printf("[preload right=%s red=%s] driving %.2f s, planned with both volleys at most %.2f s%n",
                        right, red, clock, planned);
                assertTrue(planned < AutoRoutines.AUTO_DEADLINE_S, "the whole routine fits: " + planned);
                var end = blue.get(2).getLast();
                assertEquals(L / 2, end.x(), 1e-9);
                assertEquals(W / 2, end.y(), 1e-9, "it ends at the field's centre, level with the hub");
            }
        }
    }

    @Test
    void bumpStartRoundsIntoTheTrenchAndDrivesTheSamePassClearOnBothSidesAndAlliances() {
        AutoRoutines.centerStart(false);
        for (boolean right : new boolean[] {false, true}) {
            double startY = right ? W - AutoRoutines.BUMP_START_Y : AutoRoutines.BUMP_START_Y;
            assertEquals(3.978, AutoRoutines.PRELOAD_START_X + WIDTH / 2, .002, "outer bumper on the starting line");
            for (boolean red : new boolean[] {false, true}) {
                var blue = AutoRoutines.bumpStartPaths(right);
                assertEquals(startY, blue.get(0).getFirst().y(), 1e-9);
                var paths = red ? blue.stream().map(p -> p.stream().map(AutoRoutines::flipped).toList()).toList() : blue;
                List<Run> runs = List.of(
                        drive("bump start out", paths.get(0), AutoRoutines.BUMP_START_INTAKE_OUT_AT),
                        drive("bump start return", paths.get(1), 0),
                        drive("bump start to centre", paths.get(2), -1));
                double clock = AutoRoutines.BUMP_START_LEAVE_AT_S;
                for (int leg = 0; leg < runs.size(); leg++) {
                    Run run = runs.get(leg);
                    Run canonical = red ? new Run(run.label(), blue.get(leg), run.samples().stream()
                            .map(a -> new Sample(a.t(), L - a.x(), W - a.y(),
                                    Math.IEEEremainder(a.headingDeg() + 180, 360), a.speed())).toList(), run.intakeFrom()) : run;
                    assertArrivesAndTouchesNothing(canonical, 7, true);
                    clock += run.seconds();
                    System.out.printf("[bump start right=%s red=%s] %-20s %.2f s, done at %.2f s%n",
                            right, red, run.label(), run.seconds(), clock);
                }
                double planned = clock + 3.25;
                assertTrue(planned < AutoRoutines.AUTO_DEADLINE_S, "the whole routine fits: " + planned);
            }
        }
    }

    @Test
    void theWholeRoutineFitsInAutoAndIsDrawn() throws IOException {
        Path dir = Path.of("build", "autos");
        Files.createDirectories(dir.resolve("pathplanner").resolve("paths"));
        for (int variant = 0; variant < 4; variant++) {
            boolean right = variant >= 2;
            boolean deep = variant % 2 == 1;
            List<Run> runs = driveAll(right, deep);
            double driving = runs.stream().mapToDouble(Run::seconds).sum();
            String side = (right ? "right" : "left") + "-" + (deep ? "deep" : "shallow");
            StringBuilder timing = new StringBuilder();
            double clock = 0;
            for (int i = 0; i < runs.size(); i++) {
                Run r = runs.get(i);
                clock += r.seconds();
                timing.append(String.format(Locale.ROOT, "%-17s %.2f s, done at %.2f s%n", r.label, r.seconds(), clock));
                if (i % 3 == 2) {
                    // Use the actual routine's moving-shot finish window.
                    clock += i == 2 ? AutoRoutines.firstVolleyFinishSeconds(clock)
                            : AutoRoutines.trenchBumpShotFinishSeconds(i / 3, deep);
                }
            }
            System.out.printf("[trench-bump %s] driving %.2f s%n%s", side, driving, timing);
            Files.writeString(dir.resolve("trench-bump-" + side + "-timing.txt"), timing, StandardCharsets.UTF_8);
            Files.writeString(dir.resolve("trench-bump-" + side + ".svg"), svg(runs, (right ? "Right" : "Left") + (deep ? " deep" : " shallow") + " 2-sweep", driving, right, deep), StandardCharsets.UTF_8);
            for (Run r : runs) {
                String name = (right ? "Right" : "Left") + (deep ? " deep" : " shallow") + " - " + r.label;
                Files.writeString(dir.resolve("pathplanner").resolve("paths").resolve(name + ".path"),
                        pathPlannerFile(r.points), StandardCharsets.UTF_8);
            }
            // Assess the conditional routine actually scheduled, rather than claiming the deep
            // route always fits two volleys at the reduced moving-shot speed.
            double finish = AutoRoutines.trenchBumpShotFinishSeconds();
            double firstTravel = runs.subList(0, 3).stream().mapToDouble(Run::seconds).sum();
            double firstFinish = AutoRoutines.firstVolleyFinishSeconds(firstTravel);
            double firstVolley = firstTravel + firstFinish;
            double secondCycle = runs.subList(3, 6).stream().mapToDouble(Run::seconds).sum() + finish;
            assertTrue(secondCycle <= AutoRoutines.SWEEP_2_RESERVE_S,
                    "second-cycle admission reserves its complete drive and volley: " + secondCycle);
            List<RoutineStep> steps = AutoRoutines.trenchBumpSteps(right, deep);
            var second = (RoutineStep.OnlyIfBefore) steps.get(steps.size() - 1);
            boolean secondAdmitted = firstVolley < second.beforeSeconds();
            assertTrue(secondAdmitted, "the nominal " + side + " routine must actually admit both sweeps");
            double actualFinish = secondAdmitted ? driving + firstFinish + finish : firstVolley;
            System.out.printf("[trench-bump %s] first volley %.2f s, second admitted %s, planned finish %.2f s%n",
                    side, firstVolley, secondAdmitted, actualFinish);
            assertTrue(firstVolley - firstFinish <= 9.0,
                    "first moving-shot leg must remain prompt before its bounded stationary reserve: " + firstVolley);
            assertTrue(actualFinish <= 19.0,
                    "the admitted routine must retain a second of reserve: " + actualFinish);
            assertTrue(AutoRoutines.AUTO_DEADLINE_S < 20.0);
        }
    }

    // ------------------------------------------------------------------ the picture

    @Test
    void undercutBothPassesKeepTheFullDeployedOutlineBelowThePartnerCorridorAndFitAuto() {
        for (boolean right : new boolean[] {false, true}) {
            for (boolean red : new boolean[] {false, true}) {
                var blue = AutoRoutines.undercutPaths(right);
                var paths = red ? blue.stream().map(p -> p.stream().map(AutoRoutines::flipped).toList()).toList() : blue;
                for (double tuckDelay : new double[] {0, 2.76}) {
                    List<Run> runs = List.of(drive("undercut first out", paths.get(0), 1),
                            drive("undercut first back", paths.get(1), 0, null, tuckDelay, paths.get(1).size() - 2),
                            drive("undercut first shot", paths.get(2), -1),
                            drive("undercut second out", paths.get(3), AutoRoutines.trenchBumpIntakeOutAt()[1]),
                            drive("undercut second back", paths.get(4), 0),
                            drive("undercut second shot", paths.get(5), -1));
                    for (int leg = 0; leg < runs.size(); leg++) {
                        Run run = runs.get(leg);
                        var canonical = red ? new Run(run.label(), blue.get(leg), run.samples().stream()
                                .map(s -> new Sample(s.t(), L - s.x(), W - s.y(),
                                        Math.IEEEremainder(s.headingDeg() + 180, 360), s.speed())).toList(), run.intakeFrom()) : run;
                        assertArrivesAndTouchesNothing(canonical, 7.0, true);
                        double fuelContact = 0;
                        for (Sample s : canonical.samples()) {
                            double[][] quad = outline(s, true); // Full deployed envelope throughout bump travel.
                            for (double[] corner : quad) {
                                assertTrue(corner[0] <= L / 2 - CORRIDOR_BUFFER_M,
                                        "partner corridor breached: " + run.label() + " t=" + s.t() + " x=" + corner[0] + " bound=" + (L / 2 - CORRIDOR_BUFFER_M) + " pose=" + s);
                            }
                            boolean mouthTouches = false;
                            for (int corner = 0; corner < 2; corner++) {
                                mouthTouches |= quad[corner][0] > FUEL.x0 && quad[corner][0] < FUEL.x1
                                        && quad[corner][1] > FUEL.y0 && quad[corner][1] < FUEL.y1;
                            }
                            if (mouthTouches) fuelContact += s.speed() * DT;
                        }
                        if (leg == 0 || leg == 3) assertTrue(fuelContact > 1.0,
                                "both centerward strips contact placed Fuel: " + fuelContact);
                    }
                    double firstTravel = runs.subList(0, 3).stream().mapToDouble(Run::seconds).sum();
                    double first = firstTravel + AutoRoutines.firstVolleyFinishSeconds(firstTravel);
                    double second = runs.subList(3, 6).stream().mapToDouble(Run::seconds).sum()
                            + AutoRoutines.trenchBumpShotFinishSeconds();
                    var steps = AutoRoutines.undercutSteps(right);
                    double cutoff = ((RoutineStep.OnlyIfBefore) steps.get(steps.size() - 1)).beforeSeconds();
                    System.out.printf("[undercut right=%s red=%s tuck=%.2f] first %.2f second %.2f total %.2f%n",
                            right, red, tuckDelay, first, second, first + second);
                    assertTrue(second <= AutoRoutines.SWEEP_2_RESERVE_S, "complete second route fits unchanged reserve");
                    assertTrue(first < cutoff, "both passes admitted without waiting for the tuck sensor");
                    assertTrue(first + second < AutoRoutines.AUTO_DEADLINE_S);
                    if (tuckDelay == 0) assertTrue(first + second <= 19.0, "retain nominal deadline margin");
                }
            }
        }
    }

    /** Export source-authored plans, not simulated tracking traces or invented fixed fallback starts. */
    @Test
    void exportTheEightOfferedRoutesFromCurrentJavaData() throws IOException {
        AutoRoutines.centerStart(false); // Configure the real welded field before any Red flip.
        List<Map<String, Object>> autos = new ArrayList<>();
        for (var routine : List.of(AutoRoutines.Routine.LEFT_DEEP, AutoRoutines.Routine.RIGHT_DEEP,
                AutoRoutines.Routine.LEFT_DEEP_ONE_PASS, AutoRoutines.Routine.RIGHT_DEEP_ONE_PASS)) {
            boolean right = routine == AutoRoutines.Routine.RIGHT_DEEP
                    || routine == AutoRoutines.Routine.RIGHT_DEEP_ONE_PASS;
            boolean single = routine == AutoRoutines.Routine.LEFT_DEEP_ONE_PASS
                    || routine == AutoRoutines.Routine.RIGHT_DEEP_ONE_PASS;
            var steps = single ? AutoRoutines.onePassSteps(right, true) : AutoRoutines.trenchBumpSteps(right, true);
            Map<String, Object> entry = catalogEntry(routine.label, routine.startBlue,
                    "Placed start. Both strips at own-side X7.30 reach 0.40m closer to midfield with deeper outer-Fuel contact. "
                            + "The whole authored footprint is kept below midfield minus .40m; partner dimensions/tracking remain unverified. "
                    + "Open bump crossings retain deployed intake/yaw with position correction; whole-body/gyro shot gates remain active. "
                    + "Authoring a path does not guarantee physical tracking or ball collection.");
            List<Map<String, Object>> paths = new ArrayList<>();
            entry.put("phases", catalogPhases(steps, new String[] {"initial setup"}, paths, "always"));
            entry.put("paths", paths);
            entry.put("deadlineSeconds", AutoRoutines.AUTO_DEADLINE_S);
            entry.put("partnerCorridorBoundaryOwnXM", L / 2 - CORRIDOR_BUFFER_M);
            if (!single) entry.put("secondPassReserveSeconds", AutoRoutines.SWEEP_2_RESERVE_S);
            autos.add(entry);
        }

        for (boolean right : new boolean[] {false, true}) {
            var routine = right ? AutoRoutines.Routine.RIGHT_DISRUPTOR : AutoRoutines.Routine.LEFT_DISRUPTOR;
            Map<String, Object> disruptor = catalogEntry(routine.label, routine.startBlue,
                    "Same placed trench start as one-pass. Bumper-only route; intake stays tucked and "
                    + "collection/eject/shot requests are cleared. Motion waits for actual tuck and stops "
                    + "if tuck is lost. No shooting. The curved approach sweeps at x7.60 on our half.");
            Map<String, Object> curve = catalogPath(new RoutineStep.DrivePath("Disruptor bumper curve",
                    AutoRoutines.disruptorPath(right), 12.0), "tucked throughout", "actual tuck confirmed");
            disruptor.put("paths", List.of(curve));
            disruptor.put("phases", List.of(Map.of("type", "retain_stow", "clears", "intake/eject/shoot requests"),
                    Map.of("type", "wait_for_actual_tuck", "timeoutSeconds", 3.0), curve,
                    Map.of("type", "cleanup", "drive", "zero", "power", "IDLE", "intake", "tucked")));
            disruptor.put("deadlineSeconds", AutoRoutines.AUTO_DEADLINE_S);
            autos.add(disruptor);
        }

        var centerStart = AutoRoutines.centerStart(false);
        Map<String, Object> center = catalogEntry("Center back-and-shoot", centerStart,
                "Shown path is the full nominal 77-inch retreat. Runtime starts from the live seeded pose; "
                + "an accepted fresh agreeing fix can stop it after at least 0.4 m. "
                + "The drawn endpoint is a maximum, not an exact stopping point. Normal shot gates remain active.");
        Map<String, Object> retreat = catalogPath(new RoutineStep.DrivePath("Maximum center retreat",
                AutoRoutines.centerRetreatPath(centerStart, false), 4.0), "tucked", "actual tuck confirmed");
        retreat.put("dynamicStart", true);
        retreat.put("earlyVisionStopMinimumProgressM", .4);
        center.put("paths", List.of(retreat));
        center.put("phases", List.of(Map.of("type", "wait_for_actual_tuck", "timeoutSeconds", 3.0),
                Map.of("type", "request", "request", "WARMUP_SCORE", "conditional", "actual tuck confirmed"), retreat,
                Map.of("type", "request", "request", "PREPARE_SCORE", "conditional", "valid retreat"),
                Map.of("type", "normal_aimed_shot", "until", "whole-auto deadline"),
                Map.of("type", "cleanup", "drive", "zero", "intake", "stop collection")));
        center.put("deadlineSeconds", AutoRoutines.AUTO_DEADLINE_S);
        autos.add(center);

        Map<String, Object> nothing = catalogEntry("Do nothing", null,
                "Chooser's Commands.none(); no route or fixed start. Built-in Do Nothing is a separate label for no motion.");
        nothing.put("aliases", List.of("Do Nothing"));
        nothing.put("paths", List.of());
        nothing.put("phases", List.of());
        autos.add(nothing);

        assertEquals(8, autos.size());
        assertEquals(8, autos.stream().map(a -> a.get("name")).distinct().count());
        assertTrue(autos.stream().noneMatch(a -> a.get("name").toString().toLowerCase().contains("shallow")));
        Map<String, Object> catalog = new LinkedHashMap<>();
        catalog.put("schemaVersion", 1);
        catalog.put("source", "Current AutoRoutines Java data plus NumbersAutos base fallback semantics");
        catalog.put("field", Map.of("lengthM", L, "widthM", W, "coordinates", "Blue-origin metres; headings degrees"));
        catalog.put("schematicGeometry", Map.of("obstaclesBlue", SOLID.stream().map(SweepPathsTest::catalogBox).toList(),
                "fuelBlue", catalogBox(FUEL), "structureLineX", LINE_X,
                "bumpHalfLengthM", BUMP_HALF_X, "trenchHalfLengthM", TRENCH_HALF_X,
                "trenchWidthM", TRENCH_Y, "barrierWidthM", BARRIER_Y, "bumpWidthM", BUMP_Y));
        catalog.put("robot", Map.of("bumperLengthM", LENGTH, "bumperWidthM", WIDTH, "deployedReachPastBumperM", INTAKE_REACH));
        catalog.put("selectionCaveat", "Selected on dashboard runs the chooser. A specifically named Driver Station auto runs itself.");
        catalog.put("gateCaveat", "Collection gates still require heading alignment. Deployed open-bump entries require position only, without heading or tuck waits; trench routes still require actual tuck.");
        catalog.put("autos", autos);
        String json = MiniJson.pretty(catalog);
        assertEquals(8, ((List<?>) MiniJson.readObject(json).get("autos")).size());
        Path destination = Path.of("build", "autos", "catalog.json");
        Files.createDirectories(destination.getParent());
        Files.writeString(destination, json, StandardCharsets.UTF_8);
    }

    private static Map<String, Object> catalogEntry(String name, org.wpilib.math.geometry.Pose2d start,
            String caveats) {
        Map<String, Object> entry = new LinkedHashMap<>();
        entry.put("name", name);
        entry.put("startBlue", start == null ? null : catalogPose(start));
        entry.put("startRed", start == null ? null : catalogPose(frc.lib.catalyst.util.AllianceFlipUtil.flip(start)));
        entry.put("caveats", caveats);
        return entry;
    }

    private static Map<String, Object> catalogPose(org.wpilib.math.geometry.Pose2d pose) {
        return Map.of("x", pose.getX(), "y", pose.getY(), "headingDeg", pose.getRotation().getDegrees());
    }

    private static Map<String, Object> catalogBox(Box box) {
        return Map.of("name", box.name(), "x0", box.x0(), "y0", box.y0(), "x1", box.x1(), "y1", box.y1());
    }

    private static List<Map<String, Object>> catalogPoints(List<PathPoint> points) {
        return points.stream().map(p -> Map.<String, Object>of("x", p.x(), "y", p.y(),
                "headingDeg", p.headingDeg(), "maxSpeedMps", p.maxSpeedMps(), "gateM", p.gateM(),
                "tuckGateRadiusM", p.gateM())).toList();
    }

    private static Map<String, Object> catalogPath(RoutineStep.DrivePath step, String intake, String condition) {
        Map<String, Object> result = new LinkedHashMap<>();
        result.put("type", "path");
        result.put("label", step.label());
        result.put("bluePoints", catalogPoints(step.bluePoints()));
        result.put("redPoints", catalogPoints(step.bluePoints().stream().map(AutoRoutines::flipped).toList()));
        result.put("timeoutSeconds", step.timeoutSeconds());
        result.put("conditional", condition);
        result.put("intakeAtStart", intake);
        result.put("bumpMode", step.bumpMode().name());
        result.put("requestAtPoint", step.requestAtPoint());
        result.put("request", step.request() == null ? null : step.request().name());
        result.put("shootFromPoint", step.shootFromPoint());
        if (step.shootFromPoint() >= 0) {
            result.put("postClearScoringCapMps", frc.robot.aiming.ShotAim.SCORE_SPEED_CAP_MPS);
            result.put("markerGuard", "whole deployed body clearance and fresh level gyro before shooting");
        }
        return result;
    }

    private static List<Map<String, Object>> catalogPhases(List<RoutineStep> steps, String[] intake,
            List<Map<String, Object>> paths, String condition) {
        List<Map<String, Object>> phases = new ArrayList<>();
        for (RoutineStep step : steps) {
            Map<String, Object> phase = new LinkedHashMap<>();
            switch (step) {
                case RoutineStep.Request request -> {
                    phase.put("type", "request");
                    phase.put("request", request.request().name());
                    if (request.request() == RobotRequest.STOW_INTAKE) intake[0] = "tucked";
                    if (request.request() == RobotRequest.START_INTAKE) intake[0] = "collecting";
                    if (request.request() == RobotRequest.STOP_INTAKE) intake[0] = "held collection released; carriage remains deployed; auto OUT may continue collection";
                    if (request.request() == RobotRequest.PREPARE_SCORE) intake[0] = "scoring compaction";
                }
                case RoutineStep.Power power -> { phase.put("type", "power"); phase.put("state", power.state().name()); }
                case RoutineStep.DrivePath path -> {
                    phase = catalogPath(path, intake[0], condition);
                    if (path.bluePoints().size() > 1) paths.add(phase);
                    else phase.put("type", "hold_pose");
                    if (path.request() == RobotRequest.START_INTAKE) intake[0] = "collecting after marker";
                    if (path.request() == RobotRequest.PREPARE_SCORE) intake[0] = "scoring compaction after clearance marker";
                }
                case RoutineStep.DrivePathEither choice -> {
                    phase = catalogPath(choice.whenPoseIsFresh(), intake[0], condition);
                    phase.put("otherwiseLabel", choice.otherwise().label());
                    assertEquals(choice.whenPoseIsFresh().bluePoints(), choice.otherwise().bluePoints(),
                            "catalog draws one actual guarded second-out route for both choices");
                    phase.put("otherwiseGeometrySameAsPrimary", true);
                    phase.put("choice", "fresh pose branch or otherwise; both use the same tucked, heading-gated trench route");
                    paths.add(phase);
                    intake[0] = "collecting after marker";
                }
                case RoutineStep.OnlyIfBefore timed -> {
                    phase.put("type", "only_if_before"); phase.put("beforeSeconds", timed.beforeSeconds());
                    phase.put("phases", catalogPhases(timed.steps(), intake, paths, "elapsed < " + timed.beforeSeconds() + " seconds"));
                }
                case RoutineStep.AimedShotEither shot -> {
                    phase.put("type", "normal_aimed_shot");
                    phase.put("minSeconds", shot.whenPoseIsFresh().minSeconds());
                    phase.put("maxSeconds", shot.whenPoseIsFresh().maxSeconds());
                    phase.put("otherwiseMinSeconds", shot.otherwise().minSeconds());
                    phase.put("otherwiseMaxSeconds", shot.otherwise().maxSeconds());
                    phase.put("useRemainingAutoTime", shot.whenPoseIsFresh().useRemainingAutoTime());
                    if (AutoRoutines.adaptiveFirstVolleyIndex(steps) >= 0
                            && !shot.whenPoseIsFresh().useRemainingAutoTime()) {
                        phase.put("adaptiveFinishBeforeSeconds", AutoRoutines.AUTO_DEADLINE_S - AutoRoutines.SWEEP_2_RESERVE_S - .1);
                        phase.put("finishPolicy",
                                "1.2 s minimum; at most 3.25 s, clamped at actual start for second-pass handoff");
                    }
                    if (shot.whenPoseIsFresh().useRemainingAutoTime()) {
                        phase.put("finishBeforeSeconds", AutoRoutines.AUTO_DEADLINE_S - AutoRoutines.FINAL_VOLLEY_CLEANUP_S);
                    }
                    phase.put("readiness", "normal gates remain active; a time window does not promise feeding");
                }
                case RoutineStep.AimedShot shot -> {
                    phase.put("type", "normal_aimed_shot"); phase.put("minSeconds", shot.minSeconds());
                    phase.put("maxSeconds", shot.maxSeconds());
                    phase.put("useRemainingAutoTime", shot.useRemainingAutoTime());
                    if (shot.useRemainingAutoTime()) {
                        phase.put("finishBeforeSeconds", AutoRoutines.AUTO_DEADLINE_S - AutoRoutines.FINAL_VOLLEY_CLEANUP_S);
                    }
                }
                case RoutineStep.WaitSeconds wait -> { phase.put("type", "wait"); phase.put("seconds", wait.seconds()); }
                case RoutineStep.PresetShot preset -> {
                    phase.put("type", "preset_shot"); phase.put("minSeconds", preset.minSeconds());
                    phase.put("maxSeconds", preset.maxSeconds());
                }
                case RoutineStep.Glide glide -> phase.put("type", "glide");
                case RoutineStep.WaitUntil wait -> {
                    phase.put("type", "wait_until"); phase.put("routineSeconds", wait.routineSeconds());
                }
                case RoutineStep.ShotBy shot -> {
                    phase.put("type", "aimed_shot_by"); phase.put("minSeconds", shot.minSeconds());
                    phase.put("finishBySeconds", shot.finishBySeconds());
                }
                case RoutineStep.DriveTo target -> {
                    phase.put("type", "drive_to_pose"); phase.put("label", target.label());
                    phase.put("targetBlue", catalogPose(target.blueTarget()));
                    phase.put("targetRed", catalogPose(frc.lib.catalyst.util.AllianceFlipUtil.flip(target.blueTarget())));
                    phase.put("timeoutSeconds", target.timeoutSeconds());
                }
            }
            phases.add(phase);
        }
        return phases;
    }

    private static final double PX = 90.0;
    private static final double VIEW_X0 = 0.0;
    private static final double VIEW_X1 = 10.2;

    private static double sx(double x) {
        return (x - VIEW_X0) * PX + 20;
    }

    private static double sy(double y) {
        return (W - y) * PX + 60;
    }

    private static String rect(Box b, String style) {
        return String.format(Locale.ROOT, "<rect x='%.1f' y='%.1f' width='%.1f' height='%.1f' %s/>%n",
                sx(b.x0), sy(b.y1), (b.x1 - b.x0) * PX, (b.y1 - b.y0) * PX, style);
    }

    private static String svg(List<Run> runs, String side, double driving, boolean right, boolean deep) {
        String[] colours = {"#1f6feb", "#d1242f", "#8250df", "#1a7f37", "#9a6700", "#bf3989"};
        StringBuilder s = new StringBuilder();
        double width = (VIEW_X1 - VIEW_X0) * PX + 40;
        double height = W * PX + 175;
        s.append(String.format(Locale.ROOT,
                "<svg xmlns='http://www.w3.org/2000/svg' width='%.0f' height='%.0f' viewBox='0 0 %.0f %.0f' font-family='Segoe UI, Arial, sans-serif'>%n",
                width, height, width, height));
        s.append(String.format(Locale.ROOT, "<rect width='%.0f' height='%.0f' fill='#ffffff'/>%n", width, height));
        s.append(String.format(Locale.ROOT,
                "<text x='20' y='28' font-size='20' font-weight='600' fill='#111'>%s: trench out, bump in (blue alliance frame)</text>%n", side));
        s.append(String.format(Locale.ROOT,
                "<text x='20' y='48' font-size='13' fill='#444'>Driving %.1f s of 20. Outlines are the robot every 0.4 s, the thick edge its intake. It starts sideways in the trench mouth, on the starting line.</text>%n",
                driving));
        s.append(rect(new Box("field", VIEW_X0, 0, VIEW_X1, W), "fill='#f6f8fa' stroke='#57606a' stroke-width='2'"));
        // Trenches (low ceilings), bumps (ramps), barriers and the hub.
        for (double y0 : new double[] {0, W - TRENCH_Y}) {
            s.append(rect(new Box("trench", LINE_X - TRENCH_HALF_X, y0, LINE_X + TRENCH_HALF_X, y0 + TRENCH_Y),
                    "fill='#ddf4ff' stroke='#54aeff' stroke-dasharray='6 4'"));
        }
        for (double y0 : new double[] {TRENCH_Y + BARRIER_Y, W - TRENCH_Y - BARRIER_Y - BUMP_Y}) {
            s.append(rect(new Box("bump", LINE_X - BUMP_HALF_X, y0, LINE_X + BUMP_HALF_X, y0 + BUMP_Y),
                    "fill='#fff8c5' stroke='#d4a72c'"));
        }
        for (Box b : SOLID) {
            s.append(rect(b, "fill='#57606a' stroke='#24292f'"));
        }
        s.append(rect(FUEL, "fill='#ffebe9' stroke='#ff8182' stroke-dasharray='4 3'"));
        double lineX = 0.0254 * 156.61;
        s.append(String.format(Locale.ROOT, "<line x1='%.1f' y1='%.1f' x2='%.1f' y2='%.1f' stroke='#8c959f' stroke-dasharray='2 4'/>%n",
                sx(lineX), sy(0), sx(lineX), sy(W)));
        s.append(String.format(Locale.ROOT, "<line x1='%.1f' y1='%.1f' x2='%.1f' y2='%.1f' stroke='#8c959f'/>%n",
                sx(L / 2), sy(0), sx(L / 2), sy(W)));
        label(s, LINE_X, W - TRENCH_Y / 2, "trench");
        label(s, LINE_X, TRENCH_Y / 2, "trench");
        label(s, LINE_X, W - TRENCH_Y - BARRIER_Y - BUMP_Y / 2, "bump");
        label(s, LINE_X, TRENCH_Y + BARRIER_Y + BUMP_Y / 2, "bump");
        s.append(String.format(Locale.ROOT, "<text x='%.1f' y='%.1f' font-size='12' fill='#fff' text-anchor='middle'>hub</text>%n",
                sx(LINE_X), sy(W / 2) + 4));
        label(s, L / 2, W / 2, "Fuel");
        // The tags hung in each trench that face our zone (23 and 28): what the camera on the robot's back
        // looks at as it backs in.
        for (double[] tag : new double[][] {{4.588, 7.425, 23}, {4.588, 0.644, 28}}) {
            s.append(String.format(Locale.ROOT, "<rect x='%.1f' y='%.1f' width='5' height='16' fill='#8250df'/>%n",
                    sx(tag[0]) - 5, sy(tag[1]) - 8));
            s.append(String.format(Locale.ROOT, "<text x='%.1f' y='%.1f' font-size='11' fill='#8250df'>tag %d</text>%n",
                    sx(tag[0]) + 6, sy(tag[1]) + 22, (int) tag[2]));
        }
        s.append(String.format(Locale.ROOT, "<text x='%.1f' y='%.1f' font-size='11' fill='#57606a'>starting line</text>%n", sx(lineX) + 4, sy(0) - 6));
        s.append(String.format(Locale.ROOT, "<text x='%.1f' y='%.1f' font-size='11' fill='#57606a'>centre line</text>%n", sx(L / 2) + 4, sy(0) - 6));

        for (int i = 0; i < runs.size(); i++) {
            Run r = runs.get(i);
            String c = colours[i];
            for (int k = 0; k < r.samples.size(); k += 20) {
                double[][] q = outline(r.samples.get(k), r.intakeOut(k));
                s.append(String.format(Locale.ROOT,
                        "<polygon points='%.1f,%.1f %.1f,%.1f %.1f,%.1f %.1f,%.1f' fill='%s' fill-opacity='0.07' stroke='%s' stroke-opacity='0.45'/>%n",
                        sx(q[0][0]), sy(q[0][1]), sx(q[1][0]), sy(q[1][1]), sx(q[2][0]), sy(q[2][1]), sx(q[3][0]), sy(q[3][1]), c, c));
                // The front edge, thicker: which way the intake faces.
                s.append(String.format(Locale.ROOT, "<line x1='%.1f' y1='%.1f' x2='%.1f' y2='%.1f' stroke='%s' stroke-width='3' stroke-opacity='0.6'/>%n",
                        sx(q[0][0]), sy(q[0][1]), sx(q[1][0]), sy(q[1][1]), c));
            }
            StringBuilder d = new StringBuilder();
            for (Sample p : r.samples) {
                d.append(String.format(Locale.ROOT, "%s%.1f,%.1f ", d.length() == 0 ? "M" : "L", sx(p.x()), sy(p.y())));
            }
            s.append(String.format(Locale.ROOT, "<path d='%s' fill='none' stroke='%s' stroke-width='3'/>%n", d, c));
            for (PathPoint p : r.points) {
                s.append(String.format(Locale.ROOT, "<circle cx='%.1f' cy='%.1f' r='4' fill='#fff' stroke='%s' stroke-width='2'/>%n", sx(p.x()), sy(p.y()), c));
            }
        }
        // The dashed localization branch uses the same guarded trench route.
        List<PathPoint> over = AutoRoutines.trenchBumpPaths(right, deep).get(6);
        Run overRun = drive("Sweep 2 out through trench", over, AutoRoutines.trenchBumpIntakeOutAt()[2]);
        StringBuilder od = new StringBuilder();
        for (Sample p : overRun.samples) {
            od.append(String.format(Locale.ROOT, "%s%.1f,%.1f ", od.length() == 0 ? "M" : "L", sx(p.x()), sy(p.y())));
        }
        s.append(String.format(Locale.ROOT, "<path d='%s' fill='none' stroke='#1a7f37' stroke-width='2.5' stroke-dasharray='7 6'/>%n", od));
        // Gates: position corridors; open bump entries do not require a yaw turn.
        for (Run r : runs) {
            for (PathPoint p : r.points) {
                if (p.gateM() > 0) {
                    s.append(String.format(Locale.ROOT, "<rect x='%.1f' y='%.1f' width='12' height='12' fill='#fff' stroke='#111' stroke-width='2' transform='rotate(45 %.1f %.1f)'/>%n",
                            sx(p.x()) - 6, sy(p.y()) - 6, sx(p.x()), sy(p.y())));
                }
            }
        }
        // The moving shot: where it starts and ends, and the hub it is aimed at.
        for (PathPoint shot : new PathPoint[] {runs.get(2).points.get(0), runs.get(2).points.get(runs.get(2).points.size() - 1)}) {
            s.append(String.format(Locale.ROOT, "<line x1='%.1f' y1='%.1f' x2='%.1f' y2='%.1f' stroke='#8250df' stroke-width='1.5' stroke-dasharray='5 4'/>%n",
                    sx(shot.x()), sy(shot.y()), sx(LINE_X), sy(W / 2)));
        }
        PathPoint start = runs.get(0).points.get(0);
        s.append(String.format(Locale.ROOT, "<text x='%.1f' y='%.1f' font-size='12' fill='#111' font-weight='600'>START</text>%n",
                sx(start.x()) - 20, sy(start.y()) + (start.y() > W / 2 ? -46 : 56)));

        double ly = W * PX + 78;
        double clock = 0;
        for (int i = 0; i < runs.size(); i++) {
            Run r = runs.get(i);
            clock += r.seconds();
            double lx = 20 + (i % 3) * 300;
            double y = ly + (i / 3) * 22;
            s.append(String.format(Locale.ROOT, "<rect x='%.0f' y='%.0f' width='22' height='5' fill='%s'/>%n", lx, y - 6, colours[i]));
            s.append(String.format(Locale.ROOT, "<text x='%.0f' y='%.0f' font-size='13' fill='#111'>%s: %.1f s (at %.1f)</text>%n",
                    lx + 28, y, r.label, r.seconds(), clock));
            if (i % 3 == 2) {
                clock += 0.5;
            }
        }
        s.append(String.format(Locale.ROOT,
                "<text x='20' y='%.0f' font-size='13' fill='#444'>First return shoots after bump clearance, then stops to finish. Pass 2 tucks through the trench, returns over the bump and shoots stationary. Diamonds are safety gates; dashed green is the same trench route.</text>%n",
                ly + 48));
        s.append("</svg>\n");
        return s.toString();
    }

    private static void label(StringBuilder s, double x, double y, String text) {
        s.append(String.format(Locale.ROOT, "<text x='%.1f' y='%.1f' font-size='12' fill='#57606a' text-anchor='middle'>%s</text>%n",
                sx(x), sy(y) + 4, text));
    }

    // ------------------------------------------------------------------ PathPlanner, to look at

    /**
     * The same points as a PathPlanner path, for opening in its editor. The robot does not follow this
     * file - it follows the points, with {@link PathFollower} - so the curve PathPlanner draws between
     * them is a guide to the route, not the route.
     */
    private static String pathPlannerFile(List<PathPoint> points) {
        StringBuilder w = new StringBuilder();
        StringBuilder rot = new StringBuilder();
        int n = points.size();
        for (int i = 0; i < n; i++) {
            PathPoint p = points.get(i);
            PathPoint prev = points.get(Math.max(0, i - 1));
            PathPoint next = points.get(Math.min(n - 1, i + 1));
            double dx = next.x() - prev.x();
            double dy = next.y() - prev.y();
            double d = Math.max(1e-6, Math.hypot(dx, dy));
            double reach = 0.25;
            String prevControl = i == 0 ? "null" : String.format(Locale.ROOT, "{\"x\": %.4f, \"y\": %.4f}", p.x() - dx / d * reach, p.y() - dy / d * reach);
            String nextControl = i == n - 1 ? "null" : String.format(Locale.ROOT, "{\"x\": %.4f, \"y\": %.4f}", p.x() + dx / d * reach, p.y() + dy / d * reach);
            w.append(String.format(Locale.ROOT,
                    "    {\"anchor\": {\"x\": %.4f, \"y\": %.4f}, \"prevControl\": %s, \"nextControl\": %s, \"isLocked\": false, \"linkedName\": null}%s%n",
                    p.x(), p.y(), prevControl, nextControl, i == n - 1 ? "" : ","));
            if (i > 0 && i < n - 1) {
                rot.append(String.format(Locale.ROOT, "%s    {\"waypointRelativePos\": %d.0, \"rotationDegrees\": %.1f}",
                        rot.length() == 0 ? "" : ",\n", i, p.headingDeg()));
            }
        }
        PathPoint first = points.get(0);
        PathPoint last = points.get(n - 1);
        return "{\n  \"version\": \"2025.0\",\n  \"waypoints\": [\n" + w + "  ],\n  \"rotationTargets\": [\n" + rot + "\n  ],\n"
                + "  \"constraintZones\": [],\n  \"pointTowardsZones\": [],\n  \"eventMarkers\": [],\n"
                + "  \"globalConstraints\": {\"maxVelocity\": 3.8, \"maxAcceleration\": 3.5, \"maxAngularVelocity\": 258.0, \"maxAngularAcceleration\": 720.0, \"nominalVoltage\": 12.0, \"unlimited\": false},\n"
                + String.format(Locale.ROOT, "  \"goalEndState\": {\"velocity\": 0, \"rotation\": %.1f},\n", last.headingDeg())
                + "  \"reversed\": false,\n  \"folder\": \"Trench out bump in\",\n"
                + String.format(Locale.ROOT, "  \"idealStartingState\": {\"velocity\": 0, \"rotation\": %.1f},\n", first.headingDeg())
                + "  \"useDefaultConstraints\": false\n}\n";
    }
}
