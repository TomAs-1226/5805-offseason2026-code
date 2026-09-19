package frc.robot.aiming;

import frc.lib.catalyst.logging.CatalystLog;
import org.wpilib.math.geometry.Pose2d;

/**
 * Tells Catalyst Console what X1's aiming is doing, so its field view can draw it the way Tesla draws
 * Autopilot: the target picked out, a band on the carpet from the robot to it, grey while X1 swings onto
 * it and blue once it holds it, broken into chevrons while X1 drives and stays on it.
 *
 * <p>Every loop, under {@code /Catalyst/Aim/}:
 * <ul>
 *   <li>{@code State}: IDLE, ALIGNING while turning onto the tag, ALIGNED once on it, and SOTF on it
 *       while driving faster than {@link #MOVING_MPS};
 *   <li>{@code Target}: the tag, {x, y} in field metres;
 *   <li>{@code AimPoint}: where the aim actually points - the tag, or with turret mode leading a shot,
 *       the tag moved back along the robot's velocity for the ball's time of flight;
 *   <li>{@code HeadingErrorDeg}, {@code DistanceMeters} and {@code TimeOfFlightSeconds}.
 * </ul>
 *
 * <p>X1 knows its tag relative to itself - from the camera, or remembered in a frame dead-reckoned from
 * the gyro - so the tag is placed on the field from wherever the robot's own pose puts the robot. A pose
 * that is off moves the whole drawing with the robot, but never the direction or the distance from the
 * robot to the tag, which is what Console draws.
 */
public final class AimPublisher {

    /** On target and faster than this counts as shooting on the move, m/s. */
    static final double MOVING_MPS = 0.25;

    private AimPublisher() {}

    /** The state Console draws: aiming at all, holding the target, and how fast the robot is going. */
    public static String state(boolean aiming, boolean onTarget, double speedMps) {
        return state(aiming, onTarget, speedMps > MOVING_MPS);
    }

    /** The same, with whether the robot is moving already decided - with hysteresis, see AimLatch. */
    public static String state(boolean aiming, boolean onTarget, boolean moving) {
        if (!aiming) {
            return "IDLE";
        }
        if (!onTarget) {
            return "ALIGNING";
        }
        return moving ? "SOTF" : "ALIGNED";
    }

    /**
     * A point {@code dx}, {@code dy} metres from the robot, in a frame in which the robot is heading
     * {@code robotHeadingInFrameDeg} degrees, placed on the field from {@code pose}. In the robot's own
     * frame, {ahead, left}, that heading is 0; in the gyro's dead-reckoned frame it is the gyro heading.
     * Returns {x, y} in field metres.
     */
    public static double[] onField(Pose2d pose, double robotHeadingInFrameDeg, double dx, double dy) {
        double turn = pose.getRotation().getRadians() - Math.toRadians(robotHeadingInFrameDeg);
        double c = Math.cos(turn);
        double s = Math.sin(turn);
        return new double[] {pose.getX() + dx * c - dy * s, pose.getY() + dx * s + dy * c};
    }

    /** Publish an aim. */
    public static void publish(String state, double[] target, double[] aimPoint, double headingErrorDeg,
            double distanceM, double timeOfFlightS) {
        CatalystLog.log("Aim/State", state);
        CatalystLog.log("Aim/Target", target);
        CatalystLog.log("Aim/AimPoint", aimPoint);
        // NaN stays NaN: the Console reads a heading error it cannot trust as none at all. A 0 here said
        // "exactly on target" whenever align had no sighting yet to measure from.
        CatalystLog.log("Aim/HeadingErrorDeg", headingErrorDeg);
        CatalystLog.log("Aim/DistanceMeters", distanceM);
        CatalystLog.log("Aim/TimeOfFlightSeconds", timeOfFlightS);
    }

    /** Nothing being aimed at. Console stops drawing on IDLE, so the rest is left as it was. */
    public static void idle() {
        CatalystLog.log("Aim/State", "IDLE");
    }

    /**
     * Turret mode's driver-facing state, every loop it runs, on Catalyst's robot-agnostic aim contract - the keys
     * Console (and, later, Numbers) read whatever the robot:
     * <ul>
     *   <li>{@code Ready}: a ball fed now would land - V8's on-target answer 0.25 s ahead, or with the 8f9c640 path
     *       the on-target latch;
     *   <li>{@code SpeedCapMps}: the speed governor's cap while it is holding the driver down, NaN when it is not;
     *   <li>{@code Mode}: {@code "V8"}, {@code "8f9c640"}, or {@code "stick"} when turret mode has no aim it can
     *       trust and the right stick has the rotation.
     * </ul>
     */
    public static void publishTurret(boolean ready, double speedCapMps, String mode) {
        CatalystLog.log("Aim/Ready", ready);
        CatalystLog.log("Aim/SpeedCapMps", speedCapMps);
        CatalystLog.log("Aim/Mode", mode);
    }

    /** Turret mode has ended: whatever reads Ready must not go on reading the last loop's yes. */
    public static void turretEnded() {
        CatalystLog.log("Aim/Ready", false);
    }

    /** Who has the rotation: {@code "stick"} without an aim, else the controller aiming. */
    public static String mode(boolean hasAim, boolean v8) {
        return !hasAim ? "stick" : v8 ? "V8" : "8f9c640";
    }

    /** The cap to publish: the governor's while it limits and is a number, NaN otherwise. */
    public static double speedCap(boolean limiting, double capMps) {
        return limiting && Double.isFinite(capMps) ? capMps : Double.NaN;
    }
}
