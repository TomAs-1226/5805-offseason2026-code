package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.Random;
import org.junit.jupiter.api.Test;

/**
 * A trench's mouth is a gate the robot may not pass with its intake out. Held there, its pose sits on the
 * gate's own point, and a pose is never still: the gate has to hold through that, for as long as it takes.
 */
class GateHoldsTest {
    private static final double DT = 0.02;

    /** Drives the second sweep's way out for {@code seconds}, the intake reported in from {@code tuckedAt}. */
    private static double[] drive(double seconds, double tuckedAt, double noiseM) {
        List<PathPoint> path = AutoRoutines.trenchBumpPaths(false, false).get(3);
        PathFollower follower = new PathFollower(path, PathFollower.Limits.DEFAULT);
        Random noise = new Random(5805);
        double x = path.get(0).x();
        double y = path.get(0).y();
        double heading = path.get(0).headingDeg();
        double furthestX = x;
        boolean arrived = false;
        for (double t = 0; t < seconds && !arrived; t += DT) {
            // What the robot believes: where it is, give or take.
            double seenX = x + noise.nextGaussian() * noiseM;
            double seenY = y + noise.nextGaussian() * noiseM;
            PathFollower.Output out = follower.update(seenX, seenY, heading, DT, t >= tuckedAt);
            x += out.vx() * DT;
            y += out.vy() * DT;
            double error = Math.IEEEremainder(out.headingDeg() - heading, 360.0);
            heading += Math.clamp(5.0 * error, -250.0, 250.0) * DT;
            furthestX = Math.max(furthestX, x);
            arrived = out.arrived();
        }
        return new double[] {furthestX, arrived ? 1 : 0};
    }

    @Test
    void theTrenchGateHoldsForAsLongAsTheIntakeIsOut() {
        double gateX = 3.45;
        for (double noiseM : new double[] {0.0, 0.005, 0.01, 0.02}) {
            double[] held = drive(6.0, Double.POSITIVE_INFINITY, noiseM);
            assertTrue(held[0] < gateX + 0.10, String.format(
                    "with %.0f mm of pose noise it went into the trench with the intake out: reached x=%.2f",
                    noiseM * 1000, held[0]));
            assertFalse(held[1] > 0, "and it did not finish the path");
        }
    }

    @Test
    void itGoesThroughOnceTheIntakeIsIn() {
        double[] run = drive(12.0, 2.0, 0.005);
        assertTrue(run[1] > 0, "the path was finished once the intake was in; furthest x " + run[0]);
    }
}
