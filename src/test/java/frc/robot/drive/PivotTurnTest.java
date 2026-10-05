package frc.robot.drive;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

class PivotTurnTest {

    /** The intake by the CAD: the frame's front edge, 0.343 m, and the 0.30 m the intake slides out. */
    private static final double INTAKE_M = 0.64;

    /** Steps the robot's centre and heading at what PivotTurn sends, and returns the pivot point at the end. */
    private static double[] drive(double[] pose, double pivotVx, double pivotVy, double omega, double seconds,
            double forwardM) {
        double dt = 0.0005;
        for (double t = 0.0; t < seconds - 1e-12; t += dt) {
            double[] v = PivotTurn.centreVelocity(pivotVx, pivotVy, omega, pose[2], forwardM);
            pose[0] += v[0] * dt;
            pose[1] += v[1] * dt;
            pose[2] += omega * dt;
        }
        return PivotTurn.point(pose[0], pose[1], pose[2], forwardM);
    }

    @Test
    void turningOnTheSpotLeavesTheIntakeWhereItIsAndSwingsTheBackRound() {
        // Facing east at the origin: the intake is 0.64 m east of the centre. A quarter turn to the left.
        double[] pose = {0.0, 0.0, 0.0};
        double[] intake = drive(pose, 0.0, 0.0, Math.PI / 2, 1.0, INTAKE_M);
        assertArrayEquals(new double[] {INTAKE_M, 0.0}, intake, 1e-3, "the intake has not moved");
        // The robot now faces north with the intake where it was: the centre is 0.64 m south of it.
        assertEquals(INTAKE_M, pose[0], 1e-3);
        assertEquals(-INTAKE_M, pose[1], 1e-3);
        assertEquals(Math.PI / 2, pose[2], 1e-3);
    }

    @Test
    void theIntakeGoesWhereTheStickSaysWhateverTheTurn() {
        // Driving north at 2 m/s for a second while turning from east to north: the intake moves 2 m north, straight.
        double[] pose = {0.0, 0.0, 0.0};
        double[] intake = drive(pose, 0.0, 2.0, Math.PI / 2, 1.0, INTAKE_M);
        assertArrayEquals(new double[] {INTAKE_M, 2.0}, intake, 2e-3);
        // Half way, it was on the same line: no sideways swing at any time.
        double[] half = {0.0, 0.0, 0.0};
        assertArrayEquals(new double[] {INTAKE_M, 1.0}, drive(half, 0.0, 2.0, Math.PI / 2, 0.5, INTAKE_M), 2e-3);
    }

    @Test
    void aboutTheCentreItIsTheDriversVelocityUntouched() {
        assertArrayEquals(new double[] {1.5, -0.5}, PivotTurn.centreVelocity(1.5, -0.5, 3.0, 1.0, 0.0), 0.0);
        assertArrayEquals(new double[] {1.5, -0.5}, PivotTurn.centreVelocity(1.5, -0.5, 0.0, 1.0, INTAKE_M), 0.0,
            "not turning, the pivot changes nothing");
    }

    @Test
    void theCentreIsSentTheSwingTheTurnWouldGiveTheIntakeBackwards() {
        // Facing east, turning left at 2 rad/s: the turn alone would carry the intake north at 2 x 0.64 m/s, so the
        // centre goes south at that.
        assertArrayEquals(new double[] {0.0, -2.0 * INTAKE_M}, PivotTurn.centreVelocity(0.0, 0.0, 2.0, 0.0, INTAKE_M),
            1e-12);
        // Facing north, the same turn would carry it west: the centre goes east.
        assertArrayEquals(new double[] {2.0 * INTAKE_M, 0.0},
            PivotTurn.centreVelocity(0.0, 0.0, 2.0, Math.PI / 2, INTAKE_M), 1e-12);
    }

    @Test
    void aNumberThatIsNotOneChangesNothing() {
        assertArrayEquals(new double[] {1.0, 2.0}, PivotTurn.centreVelocity(1.0, 2.0, Double.NaN, 0.0, INTAKE_M), 0.0);
        assertArrayEquals(new double[] {1.0, 2.0}, PivotTurn.centreVelocity(1.0, 2.0, 1.0, Double.NaN, INTAKE_M), 0.0);
        assertArrayEquals(new double[] {1.0, 2.0}, PivotTurn.centreVelocity(1.0, 2.0, 1.0, 0.0, Double.NaN), 0.0);
    }
}
