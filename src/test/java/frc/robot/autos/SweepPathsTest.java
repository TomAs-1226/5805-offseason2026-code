package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.field.RebuiltField;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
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

    private static final double DT = 0.02;

    /** Over the bumpers (27 x 28.5 in frame, 3.5 in bumpers), and how far the intake reaches past the front. */
    private static final double LENGTH = 0.864;
    private static final double WIDTH = 0.902;
    private static final double INTAKE_REACH = 0.17;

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
    private static Run drive(String label, List<PathPoint> points, int intakeOutAtPoint) {
        PathFollower follower = new PathFollower(points, PathFollower.Limits.DEFAULT);
        double x = points.get(0).x();
        double y = points.get(0).y();
        double heading = points.get(0).headingDeg();
        double vx = 0;
        double vy = 0;
        List<Sample> samples = new ArrayList<>();
        samples.add(new Sample(0, x, y, heading, 0));
        int intakeFrom = Integer.MAX_VALUE;
        for (double t = DT; t < 12.0; t += DT) {
            PathFollower.Output out = follower.update(x, y, DT);
            if (intakeOutAtPoint >= 0 && intakeFrom == Integer.MAX_VALUE
                    && out.progressM() >= follower.distanceAt(intakeOutAtPoint)) {
                intakeFrom = samples.size();
            }
            double dvx = out.vx() - vx;
            double dvy = out.vy() - vy;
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

    private static List<Run> driveAll(boolean right) {
        List<List<PathPoint>> p = AutoRoutines.trenchBumpPaths(right);
        int[] intakeAt = AutoRoutines.trenchBumpIntakeOutAt();
        return List.of(
                drive("Sweep 1 out", p.get(0), intakeAt[0]),
                drive("Sweep 1 back", p.get(1), -1),
                drive("Sweep 2 out", p.get(2), intakeAt[1]),
                drive("Sweep 2 back", p.get(3), -1));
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

    private static void checkClear(boolean right) {
        for (Run run : driveAll(right)) {
            Sample end = run.samples.get(run.samples.size() - 1);
            PathPoint goal = run.points.get(run.points.size() - 1);
            assertEquals(goal.x(), end.x(), 0.08, run.label + " ends at its last point (x)");
            assertEquals(goal.y(), end.y(), 0.08, run.label + " ends at its last point (y)");
            assertTrue(run.seconds() < 7.0, run.label + " is inside its timeout: " + run.seconds());
            for (int k = 0; k < run.samples.size(); k++) {
                Sample s = run.samples.get(k);
                double[][] quad = outline(s, run.intakeOut(k));
                for (double[] c : quad) {
                    assertTrue(c[0] > 0.03 && c[0] < L - 0.03 && c[1] > 0.03 && c[1] < W - 0.03,
                            String.format("%s leaves the field at t=%.2f (%.2f, %.2f)", run.label, s.t(), c[0], c[1]));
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
                boolean onBump = Math.abs(s.x() - LINE_X) < BUMP_HALF_X && !underTrench;
                if (onBump) {
                    double offSquare = Math.abs(Math.IEEEremainder(s.headingDeg(), 180.0));
                    assertTrue(offSquare < 6.0, String.format(
                            "%s is not square to the bump at t=%.2f: heading %.1f", run.label, s.t(), s.headingDeg()));
                    assertTrue(s.speed() < 2.0, run.label + " is too fast on the bump: " + s.speed());
                }
            }
        }
    }

    @Test
    void theLeftRoutineTouchesNothingAndStaysSquareWhereItMust() {
        checkClear(false);
    }

    @Test
    void theRightRoutineTouchesNothingAndStaysSquareWhereItMust() {
        checkClear(true);
    }

    @Test
    void theRightRoutineIsTheLeftOneReflected() {
        List<List<PathPoint>> left = AutoRoutines.trenchBumpPaths(false);
        List<List<PathPoint>> right = AutoRoutines.trenchBumpPaths(true);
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
        for (boolean right : new boolean[] {false, true}) {
            List<List<PathPoint>> p = AutoRoutines.trenchBumpPaths(right);
            for (int i = 1; i < p.size(); i++) {
                PathPoint end = p.get(i - 1).get(p.get(i - 1).size() - 1);
                PathPoint start = p.get(i).get(0);
                assertEquals(end.x(), start.x(), 1e-9);
                assertEquals(end.y(), start.y(), 1e-9);
                assertEquals(end.headingDeg(), start.headingDeg(), 1e-9);
            }
            PathPoint first = p.get(0).get(0);
            var start = (right ? AutoRoutines.Routine.TRENCH_BUMP_RIGHT : AutoRoutines.Routine.TRENCH_BUMP_LEFT).startBlue;
            assertEquals(start.getX(), first.x(), 1e-9);
            assertEquals(start.getY(), first.y(), 1e-9);
            assertEquals(start.getRotation().getDegrees(), first.headingDeg(), 1e-9);
        }
    }

    @Test
    void eachSweepRunsThroughTheFuel() {
        for (Run run : driveAll(false)) {
            if (!run.sweeps()) {
                continue;
            }
            double inFuel = 0;
            for (int i = Math.max(1, run.intakeFrom); i < run.samples.size(); i++) {
                Sample s = run.samples.get(i);
                // The intake's mouth, at the front of the robot.
                double mx = s.x() + (LENGTH / 2 + INTAKE_REACH) * Math.cos(Math.toRadians(s.headingDeg()));
                double my = s.y() + (LENGTH / 2 + INTAKE_REACH) * Math.sin(Math.toRadians(s.headingDeg()));
                if (mx > FUEL.x0 && mx < FUEL.x1 && my > FUEL.y0 && my < FUEL.y1) {
                    inFuel += s.speed() * DT;
                }
            }
            assertTrue(inFuel > 1.5, run.label + " sweeps " + inFuel + " m of the Fuel");
        }
    }

    @Test
    void theWholeRoutineFitsInAutoAndIsDrawn() throws IOException {
        Path dir = Path.of("build", "autos");
        Files.createDirectories(dir.resolve("pathplanner").resolve("paths"));
        for (boolean right : new boolean[] {false, true}) {
            List<Run> runs = driveAll(right);
            double driving = runs.stream().mapToDouble(Run::seconds).sum();
            String side = right ? "right" : "left";
            StringBuilder timing = new StringBuilder();
            double clock = 0;
            for (int i = 0; i < runs.size(); i++) {
                Run r = runs.get(i);
                clock += r.seconds();
                timing.append(String.format(Locale.ROOT, "%-13s %.2f s, done at %.2f s%n", r.label, r.seconds(), clock));
                if (i % 2 == 1) {
                    timing.append(String.format(Locale.ROOT, "  shot %d       2.00 to 3.25 s, done at %.2f to %.2f s%n",
                            i / 2 + 1, clock + 2.0, clock + 3.25));
                    clock += 2.0;
                }
            }
            System.out.printf("[trench-bump %s] driving %.2f s%n%s", side, driving, timing);
            Files.writeString(dir.resolve("trench-bump-" + side + "-timing.txt"), timing, StandardCharsets.UTF_8);
            Files.writeString(dir.resolve("trench-bump-" + side + ".svg"), svg(runs, side, driving), StandardCharsets.UTF_8);
            for (Run r : runs) {
                String name = "TrenchBump " + (right ? "Right" : "Left") + " - " + r.label;
                Files.writeString(dir.resolve("pathplanner").resolve("paths").resolve(name + ".path"),
                        pathPlannerFile(r.points), StandardCharsets.UTF_8);
            }
            // The first shot must be over, and the second begun with its shortest window still to run.
            assertTrue(driving + 2 * 2.0 <= 20.0,
                    "driving " + driving + " s plus two shots of 2 s does not fit in 20 s");
        }
    }

    // ------------------------------------------------------------------ the picture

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

    private static String svg(List<Run> runs, String side, double driving) {
        String[] colours = {"#1f6feb", "#d1242f", "#1a7f37", "#9a6700"};
        StringBuilder s = new StringBuilder();
        double width = (VIEW_X1 - VIEW_X0) * PX + 40;
        double height = W * PX + 150;
        s.append(String.format(Locale.ROOT,
                "<svg xmlns='http://www.w3.org/2000/svg' width='%.0f' height='%.0f' viewBox='0 0 %.0f %.0f' font-family='Segoe UI, Arial, sans-serif'>%n",
                width, height, width, height));
        s.append(String.format(Locale.ROOT, "<rect width='%.0f' height='%.0f' fill='#ffffff'/>%n", width, height));
        s.append(String.format(Locale.ROOT,
                "<text x='20' y='28' font-size='20' font-weight='600' fill='#111'>Trench out, bump in - %s (blue alliance frame)</text>%n", side));
        s.append(String.format(Locale.ROOT,
                "<text x='20' y='48' font-size='13' fill='#444'>Driving %.1f s of 20. Outlines are the robot every 0.4 s; the intake comes out once clear of the trench. Blue driver station is on the left.</text>%n",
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
        // The shot, and where it is aimed.
        PathPoint shot = runs.get(1).points.get(runs.get(1).points.size() - 1);
        s.append(String.format(Locale.ROOT, "<line x1='%.1f' y1='%.1f' x2='%.1f' y2='%.1f' stroke='#8250df' stroke-width='2' stroke-dasharray='5 4'/>%n",
                sx(shot.x()), sy(shot.y()), sx(LINE_X), sy(W / 2)));
        s.append(String.format(Locale.ROOT, "<text x='%.1f' y='%.1f' font-size='12' fill='#8250df'>shoot (%.1f m)</text>%n",
                sx(shot.x()) - 30, sy(shot.y()) + (shot.y() > W / 2 ? -52 : 62), Math.hypot(LINE_X - shot.x(), W / 2 - shot.y())));
        PathPoint start = runs.get(0).points.get(0);
        s.append(String.format(Locale.ROOT, "<text x='%.1f' y='%.1f' font-size='12' fill='#111' font-weight='600'>START</text>%n",
                sx(start.x()) - 20, sy(start.y()) + (start.y() > W / 2 ? -46 : 56)));

        double ly = W * PX + 82;
        double lx = 20;
        double clock = 0;
        for (int i = 0; i < runs.size(); i++) {
            Run r = runs.get(i);
            clock += r.seconds();
            s.append(String.format(Locale.ROOT, "<rect x='%.0f' y='%.0f' width='22' height='5' fill='%s'/>%n", lx, ly - 6, colours[i]));
            s.append(String.format(Locale.ROOT, "<text x='%.0f' y='%.0f' font-size='13' fill='#111'>%s: %.1f s (clock %.1f s)</text>%n",
                    lx + 28, ly, r.label, r.seconds(), clock));
            lx += 250;
            if (i % 2 == 1) {
                clock += 2.0;
            }
        }
        s.append(String.format(Locale.ROOT,
                "<text x='20' y='%.0f' font-size='13' fill='#444'>Each shot takes 2.0 to 3.25 s from behind the bump. Points are the path's waypoints; the line is the robot's centre.</text>%n",
                ly + 26));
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
                + "  \"globalConstraints\": {\"maxVelocity\": 3.2, \"maxAcceleration\": 3.0, \"maxAngularVelocity\": 258.0, \"maxAngularAcceleration\": 720.0, \"nominalVoltage\": 12.0, \"unlimited\": false},\n"
                + String.format(Locale.ROOT, "  \"goalEndState\": {\"velocity\": 0, \"rotation\": %.1f},\n", last.headingDeg())
                + "  \"reversed\": false,\n  \"folder\": \"Trench out bump in\",\n"
                + String.format(Locale.ROOT, "  \"idealStartingState\": {\"velocity\": 0, \"rotation\": %.1f},\n", first.headingDeg())
                + "  \"useDefaultConstraints\": false\n}\n";
    }
}
