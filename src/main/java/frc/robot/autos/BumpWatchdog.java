package frc.robot.autos;

/**
 * Last resort for a deployed bump return: when the guard has held a path that wants to move at
 * zero for {@link #STUCK_SECONDS}, the rest of the leg follows the authored path directly, so the
 * routine still crosses and reaches its shot. Shorter holds and gate waits pass through unchanged;
 * the normal shot gates (aim, RPM, feed) still decide when it fires.
 */
final class BumpWatchdog {
    static final double STUCK_SECONDS = 1.0;
    private static final double HELD_MPS = .05;
    private static final double WANTS_TO_MOVE_MPS = .30;

    private double heldSince = Double.NaN;
    private boolean forced;

    BumpTraversal.Result filter(BumpTraversal.Result guarded, PathFollower.Output out, double now) {
        if (!forced) {
            boolean held = Double.isFinite(now) && !out.holdingAtGate()
                    && Math.hypot(guarded.vx(), guarded.vy()) < HELD_MPS
                    && Math.hypot(out.vx(), out.vy()) > WANTS_TO_MOVE_MPS;
            if (!held) {
                heldSince = Double.NaN;
                return guarded;
            }
            if (!Double.isFinite(heldSince)) heldSince = now;
            if (now - heldSince < STUCK_SECONDS) return guarded;
            forced = true;
        }
        if (out.holdingAtGate()) return new BumpTraversal.Result(0, 0, out.headingDeg(), false, false, false);
        return new BumpTraversal.Result(out.vx(), out.vy(), out.headingDeg(), true, true, false);
    }

    boolean forced() { return forced; }
}
