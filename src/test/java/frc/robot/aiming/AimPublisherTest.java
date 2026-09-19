package frc.robot.aiming;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/** What X1 tells Console about its aim: the state, and the tag placed on the field. */
class AimPublisherTest {

    private static final double EPS = 1e-9;

    @Test
    void stateFollowsAimingHoldingAndMoving() {
        assertEquals("IDLE", AimPublisher.state(false, true, 2.0));
        assertEquals("ALIGNING", AimPublisher.state(true, false, 0.0));
        assertEquals("ALIGNING", AimPublisher.state(true, false, 2.0));
        assertEquals("ALIGNED", AimPublisher.state(true, true, 0.1));
        assertEquals("SOTF", AimPublisher.state(true, true, 1.2));
    }

    @Test
    void theModeSaysWhoHasTheRotation() {
        assertEquals("V8", AimPublisher.mode(true, true));
        assertEquals("8f9c640", AimPublisher.mode(true, false));
        assertEquals("stick", AimPublisher.mode(false, true));
        assertEquals("stick", AimPublisher.mode(false, false));
    }

    @Test
    void theSpeedCapIsPublishedOnlyWhileItHoldsTheDriverDown() {
        assertEquals(2.4, AimPublisher.speedCap(true, 2.4), 0.0);
        assertTrue(Double.isNaN(AimPublisher.speedCap(false, 2.4)), "not limiting: NaN");
        assertTrue(Double.isNaN(AimPublisher.speedCap(true, Double.POSITIVE_INFINITY)), "no cap at all: NaN");
        assertTrue(Double.isNaN(AimPublisher.speedCap(true, Double.NaN)));
    }

    @Test
    void turretStateReachesTheAimContractAndEndingTurretModeClearsReady() {
        var nt = org.wpilib.networktables.NetworkTableInstance.getDefault();
        AimPublisher.publishTurret(true, 2.5, "V8");
        assertTrue(nt.getBooleanTopic("/Catalyst/Aim/Ready").subscribe(false).get());
        assertEquals(2.5, nt.getDoubleTopic("/Catalyst/Aim/SpeedCapMps").subscribe(0.0).get(), 0.0);
        assertEquals("V8", nt.getStringTopic("/Catalyst/Aim/Mode").subscribe("").get());
        AimPublisher.turretEnded();
        assertFalse(nt.getBooleanTopic("/Catalyst/Aim/Ready").subscribe(true).get());
    }

    @Test
    void aPointAheadOfTheRobotIsAheadOfItOnTheField() {
        // Facing +y on the field: a metre ahead is a metre up the field, a metre left is a metre toward -x.
        Pose2d pose = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(90));
        double[] ahead = AimPublisher.onField(pose, 0.0, 1.0, 0.0);
        assertEquals(2.0, ahead[0], EPS);
        assertEquals(4.0, ahead[1], EPS);
        double[] left = AimPublisher.onField(pose, 0.0, 0.0, 1.0);
        assertEquals(1.0, left[0], EPS);
        assertEquals(3.0, left[1], EPS);
    }

    @Test
    void theGyrosFrameIsTurnedOntoTheField() {
        // The gyro reads 30 degrees while the pose says 90: a point a metre ahead of the robot sits at 30
        // degrees in the gyro's frame, and must land a metre ahead of the robot on the field.
        Pose2d pose = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(90));
        double gyro = 30.0;
        double dx = Math.cos(Math.toRadians(gyro));
        double dy = Math.sin(Math.toRadians(gyro));
        double[] onField = AimPublisher.onField(pose, gyro, dx, dy);
        assertEquals(2.0, onField[0], EPS);
        assertEquals(4.0, onField[1], EPS);
    }
}
