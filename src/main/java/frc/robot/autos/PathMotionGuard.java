package frc.robot.autos;

import java.util.List;
import org.wpilib.math.geometry.Pose2d;

/** Navigation faults never advance a path. Recovery cannot silently discard a passed gate. */
final class PathMotionGuard {
    enum Decision { TRACK, HOLD, RESUME, BLOCKED }
    /** Match the follower's existing bounded forward/backward rejoin search, never reset its gates. */
    private static final double MAX_REPAIR_M = 1.2;
    private final List<PathPoint> points;
    private double lastTime = Double.NaN;
    private Pose2d lastGoodPose;
    private boolean clockUnrecoverable;
    private boolean faulted;
    private boolean blocked;
    private String reason = "";

    PathMotionGuard(List<PathPoint> points) {
        this.points = List.copyOf(points);
    }

    Decision update(double now, Pose2d pose, boolean usable) {
        boolean clock = Double.isFinite(now) && (!Double.isFinite(lastTime)
                || now >= lastTime);
        double previousTime = lastTime;
        lastTime = Double.isFinite(now) ? now : Double.NaN;
        if (blocked) return Decision.HOLD;
        if (!usable || !finite(pose) || !clock) {
            faulted = true;
            clockUnrecoverable |= !Double.isFinite(now) || Double.isFinite(previousTime) && now < previousTime;
            reason = !clock ? "NAVIGATION CLOCK INVALID" : !usable ? "MOTION UNUSABLE" : "NAVIGATION POSE INVALID";
            return Decision.HOLD;
        }
        // Motion freshness is certified by the provider's actual sensor timestamps. A delayed
        // controller tick is not another sensor fault when that independent evidence is current.
        if (!faulted) { reason = ""; return Decision.TRACK; }
        faulted = false;
        if (clockUnrecoverable || !safeResume(pose)) {
            blocked = true;
            reason = clockUnrecoverable ? "RECOVERY CLOCK INVALID" : "POSE REPAIR TOO LARGE";
            return Decision.BLOCKED;
        }
        // This never restarts the leg or bump timers. Their original bounded timeouts still
        // apply; elapsed hold time alone cannot reject a fresh repair at the same checkpoint.
        reason = "validated repair at retained checkpoint";
        return Decision.RESUME;
    }

    /** Called only after a trusted frame actually projected onto the follower. */
    void projected(Pose2d pose, double progress) {
        lastGoodPose = pose;
    }

    List<PathPoint> points() { return points; }
    String reason() { return reason; }

    private boolean safeResume(Pose2d pose) {
        if (lastGoodPose == null) {
            PathPoint start = points.get(0);
            return Math.hypot(pose.getX() - start.x(), pose.getY() - start.y()) <= MAX_REPAIR_M;
        }
        // Fresh actual gyro heading belongs to the follower's heading/gate checks, including
        // its strict square-entry rule and BumpTraversal's physical alignment protection.
        return pose.getTranslation().getDistance(lastGoodPose.getTranslation()) <= MAX_REPAIR_M;
    }

    private static boolean finite(Pose2d pose) {
        return pose != null && Double.isFinite(pose.getX()) && Double.isFinite(pose.getY())
                && Double.isFinite(pose.getRotation().getRadians());
    }
}
