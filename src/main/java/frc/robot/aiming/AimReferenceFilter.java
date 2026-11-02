package frc.robot.aiming;

/** Measured-motion reference input only; never supplies a ballistic solution or shot permission. */
final class AimReferenceFilter {
    private static final double MAX_GAP_S = .10;
    record State(double x, double y, double vx, double vy, double omega) {}

    private State state;
    private double lastNow, lastSample, lastProgress;
    private double rawVx, rawVy;
    private double rejectedThrough = Double.NEGATIVE_INFINITY;

    void reset() {
        state = null;
        rejectedThrough = Double.NEGATIVE_INFINITY;
    }

    /**
     * Positions have already been projected to {@code now}; sensor time identifies independent
     * observations and can have a different clock origin. Predict translation with measured motion,
     * then smooth only its position innovation. Constant velocity therefore incurs no pose lag.
     * A repeated frame may predict, but cannot count as another correction or refresh freshness.
     */
    State update(double now, double sampleTime, double x, double y,
            double vx, double vy, double omega, double smoothingS) {
        if (!(Double.isFinite(now) && Double.isFinite(sampleTime) && Double.isFinite(x)
                && Double.isFinite(y) && Double.isFinite(vx) && Double.isFinite(vy)
                && Double.isFinite(omega))) {
            reset();
            return null;
        }
        if (sampleTime <= rejectedThrough) return null;
        if (state == null) {
            state = new State(x, y, vx, vy, omega);
            lastNow = lastProgress = now;
            lastSample = sampleTime;
            rawVx = vx;
            rawVy = vy;
            return state;
        }
        double dt = now - lastNow, sensorDt = sampleTime - lastSample;
        if (!(dt > 0 && dt <= MAX_GAP_S + 1e-9) || sensorDt < 0
                || sensorDt > MAX_GAP_S + 1e-9 || now - lastProgress > MAX_GAP_S + 1e-9) {
            rejectedThrough = Math.max(lastSample, sampleTime);
            state = null;
            return null;
        }
        boolean newFrame = sensorDt > 0;
        double px = state.x() + (newFrame ? (rawVx + vx) * .5 : rawVx) * dt;
        double py = state.y() + (newFrame ? (rawVy + vy) * .5 : rawVy) * dt;
        double k = !newFrame ? 0 : smoothingS > 0 ? -Math.expm1(-sensorDt / smoothingS) : 1;
        state = new State(px + k * (x - px), py + k * (y - py),
                state.vx() + k * (vx - state.vx()), state.vy() + k * (vy - state.vy()),
                state.omega() + k * (omega - state.omega()));
        lastNow = now;
        if (newFrame) {
            lastSample = sampleTime;
            lastProgress = now;
            rawVx = vx;
            rawVy = vy;
        }
        return state;
    }
}
