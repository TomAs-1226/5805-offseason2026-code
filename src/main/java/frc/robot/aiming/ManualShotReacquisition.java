package frc.robot.aiming;

/** A held teleop shot yields yaw to the driver and needs a new accepted fix after that turn. */
public final class ManualShotReacquisition {
    private boolean turning;
    private boolean needsFix;
    private double afterCaptureSeconds = Double.NaN;

    /**
     * A raw camera target or ordinary odometry update is not a fix. The caller supplies only the
     * latest fused frame's capture time, with usability/agreement checked independently.
     */
    public void update(double now, boolean teleopEnabled, boolean normalScoreHeld,
            boolean driverTurning, double acceptedCaptureSeconds, boolean usableAgreeingFix) {
        if (!teleopEnabled) {
            reset();
            return;
        }
        turning = normalScoreHeld && driverTurning;
        // Once a shot's override armed the latch, releasing RT must not make a frame captured
        // during continued driver yaw count as post-turn evidence.
        if (driverTurning && (normalScoreHeld || needsFix)) {
            needsFix = true;
            afterCaptureSeconds = Double.isFinite(now) ? now : Double.POSITIVE_INFINITY;
            return;
        }
        double age = now - acceptedCaptureSeconds;
        if (needsFix && usableAgreeingFix && Double.isFinite(now)
                && Double.isFinite(acceptedCaptureSeconds) && Double.isFinite(age)
                && age >= 0.0 && age <= .25 && acceptedCaptureSeconds > afterCaptureSeconds) {
            needsFix = false;
        }
    }

    public boolean turning() { return turning; }
    public boolean needsFix() { return needsFix; }

    /** Mode exit/disable clears the session; an ordinary RT release does not call this. */
    public void reset() {
        turning = false;
        needsFix = false;
        afterCaptureSeconds = Double.NaN;
    }
}
