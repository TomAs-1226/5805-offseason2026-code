package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.RebuiltField;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/** Semantic heading checks for all selectable moving routes, independent of flip implementation. */
class SelectableAutoHeadingTest {
    @org.junit.jupiter.api.BeforeAll static void configureRegisteredField() {
        // NumbersAutos constructs this start before registering any sweep or disruptor.
        AutoRoutines.centerStart(false);
    }

    private static List<RoutineStep.DrivePath> paths(List<RoutineStep> steps) {
        var result = new ArrayList<RoutineStep.DrivePath>();
        for (var step : steps) {
            if (step instanceof RoutineStep.DrivePath path) result.add(path);
            else if (step instanceof RoutineStep.DrivePathEither either) {
                result.add(either.whenPoseIsFresh());
                result.add(either.otherwise());
            } else if (step instanceof RoutineStep.OnlyIfBefore nested) result.addAll(paths(nested.steps()));
        }
        return result;
    }

    private static void heading(double expectedDeg, double actualDeg, String context) {
        assertEquals(0, Math.IEEEremainder(actualDeg - expectedDeg, 360), 1e-8, context);
    }

    private static PathPoint actual(PathPoint blue, boolean red, String context) {
        var point = red ? AutoRoutines.flipped(blue) : blue;
        assertEquals(red ? RebuiltField.FIELD_LENGTH_X - blue.x() : blue.x(), point.x(), 1e-9, context);
        assertEquals(red ? RebuiltField.FIELD_WIDTH_Y - blue.y() : blue.y(), point.y(), 1e-9, context);
        heading(blue.headingDeg() + (red ? 180 : 0), point.headingDeg(), context);
        return point;
    }

    private static void rearFacesHub(PathPoint point, boolean red, String context) {
        var hub = red ? RebuiltField.RED_HUB_CENTER : RebuiltField.BLUE_HUB_CENTER;
        double bearing = Math.toDegrees(Math.atan2(hub.getY() - point.y(), hub.getX() - point.x()));
        assertTrue(Math.abs(Math.IEEEremainder(point.headingDeg() + 180 - bearing, 360)) < 5,
                context + ": rear shooter, rather than the intake, must face our hub");
    }

    @Test void allOneAndTwoPassReturnsAcquireTheirOwnHubWithTheRearShooterOnBothAlliances() {
        // Use the actual one-pass and nested two-pass step lists, including both fresh/no-fix branches.
        for (boolean right : new boolean[] {false, true}) {
            for (boolean onePass : new boolean[] {false, true}) {
                var steps = onePass ? AutoRoutines.onePassSteps(right, true)
                        : AutoRoutines.trenchBumpSteps(right, true);
                var paths = paths(steps);
                for (boolean red : new boolean[] {false, true}) {
                    int returns = 0;
                    for (var path : paths) {
                        String context = "right=" + right + " onePass=" + onePass + " red=" + red + " " + path.label();
                        for (var blue : path.bluePoints()) actual(blue, red, context);
                        var end = actual(path.bluePoints().getLast(), red, context);
                        if (AutoRoutines.containsBumpCrossing(path.bluePoints())) {
                            returns++;
                            heading((right ? -150 : 150) + (red ? 180 : 0), end.headingDeg(), context);
                            rearFacesHub(end, red, context);
                        } else if (path.request() == RobotRequest.START_INTAKE) {
                            heading((right ? 90 : -90) + (red ? 180 : 0), end.headingDeg(), context);
                        }
                    }
                    assertEquals(onePass ? 1 : 2, returns, "both physical return volleys must be covered");
                }
            }
        }
    }

    @Test void bothDisruptorsKeepTheirTrenchHeadingThroughTheCurveOnEitherAlliance() {
        for (boolean right : new boolean[] {false, true}) {
            var path = AutoRoutines.disruptorPath(right);
            for (boolean red : new boolean[] {false, true}) {
                String context = "disruptor right=" + right + " red=" + red;
                for (var blue : path) {
                    var point = actual(blue, red, context);
                    heading((right ? 90 : -90) + (red ? 180 : 0), point.headingDeg(), context);
                }
                var start = actual(path.getFirst(), red, context);
                var end = actual(path.getLast(), red, context);
                assertTrue((end.y() - start.y()) * Math.sin(Math.toRadians(start.headingDeg())) > 0,
                        "the front leads the cross-field disruption, with no unnecessary hub-facing turn");
            }
        }
    }

    @Test void centerRetreatMovesTowardOurWallAndKeepsTheRearFacingTheHubOnBothAlliances() {
        for (boolean red : new boolean[] {false, true}) {
            var start = AutoRoutines.centerStart(red);
            heading(red ? 0 : 180, start.getRotation().getDegrees(), "center placed start");
            for (double offsetY : new double[] {-.05, 0, .05}) {
                // A fresh camera can retain a slightly displaced starting position and heading.
                var observed = new Pose2d(start.getX(), start.getY() + offsetY,
                        start.getRotation().plus(Rotation2d.fromDegrees(12)));
                var path = AutoRoutines.centerRetreatPath(observed, red);
                var first = path.getFirst();
                var last = path.getLast();
                String context = "center red=" + red + " offsetY=" + offsetY;
                for (var point : path) {
                    heading(red ? 0 : 180, point.headingDeg(), context);
                    rearFacesHub(point, red, context);
                }
                assertEquals((red ? 1 : -1) * AutoRoutines.CENTER_RETREAT_M, last.x() - first.x(), 1e-9, context);
                assertEquals(first.y(), last.y(), 1e-9, context);
            }
        }
    }
}
