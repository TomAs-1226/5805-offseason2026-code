package frc.robot.autos;

import org.wpilib.math.geometry.Translation2d;

/**
 * Closes the last gap to an auto volley's shot point while the volley runs. Wheels slip on the bump
 * and the cameras are held over it, so a return can end on the wheels' pose well short of where it
 * meant to stop: in CAMIS Q17 and Q22 the cameras moved the pose 0.65 m back toward the bump just
 * after the robot stopped, and both second volleys were shot from x 2.6 instead of 1.9. This drives
 * the robot to the point it was sent to, slowly enough to keep shooting on the move.
 */
public final class VolleyCreep {
    /** Under the shot's 0.75 m/s cap, so a moving volley stays allowed. */
    static final double MAX_MPS = 0.6;
    /** Start only for a real correction, stop close enough to call it there. */
    static final double START_M = 0.25;
    static final double STOP_M = 0.10;
    /** A gap this large is not a correction but a pose to distrust: hold still instead. */
    static final double IMPLAUSIBLE_M = 1.2;
    private static final double GAIN_PER_S = 1.5;

    private boolean moving;

    public void reset() {
        moving = false;
    }

    /** The field velocity toward {@code target} (m/s, blue origin); zero when there or unknown. */
    public double[] velocity(Translation2d pose, Translation2d target) {
        if (pose == null || target == null) {
            moving = false;
            return new double[] {0, 0};
        }
        double dx = target.getX() - pose.getX(), dy = target.getY() - pose.getY();
        double gap = Math.hypot(dx, dy);
        if (!Double.isFinite(gap) || gap > IMPLAUSIBLE_M) {
            moving = false;
        } else if (gap > START_M) {
            moving = true;
        } else if (gap < STOP_M) {
            moving = false;
        }
        if (!moving) return new double[] {0, 0};
        double speed = Math.min(MAX_MPS, GAIN_PER_S * gap);
        return new double[] {dx / gap * speed, dy / gap * speed};
    }
}
