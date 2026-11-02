package frc.robot.aiming;

import java.util.ArrayDeque;

/** Signed, time-weighted zero-motion evidence for reference quieting only; never a shot/pose gate. */
final class MeasuredStillness {
  static final double WINDOW_SECONDS = .12;
  private static final double MAX_GAP_SECONDS = .10;
  private static final double MAX_MEAN_SPEED_MPS = .01;
  private static final double MAX_MEAN_YAW_RADPS = .02;
  private record Frame(double time, double vx, double vy, double yaw) {}
  private final ArrayDeque<Frame> frames = new ArrayDeque<>();
  private double lastNow = Double.NaN;
  private double lastReceipt = Double.NaN;
  private double quietSince = Double.NaN;
  private boolean still;

  void reset() {
    frames.clear();
    lastNow = lastReceipt = quietSince = Double.NaN;
    still = false;
  }

  boolean observe(double now, double sampleTime, double vx, double vy, double yaw) {
    if (!(Double.isFinite(now) && Double.isFinite(sampleTime) && Double.isFinite(vx)
        && Double.isFinite(vy) && Double.isFinite(yaw))) { reset(); return false; }
    if (Double.isFinite(lastNow) && (now < lastNow || now - lastNow > MAX_GAP_SECONDS + 1e-9)) reset();
    lastNow = now;
    Frame last = frames.peekLast();
    if (last != null && (sampleTime < last.time() - 1e-9
        || sampleTime - last.time() > MAX_GAP_SECONDS + 1e-9
        || now - lastReceipt > MAX_GAP_SECONDS + 1e-9)) {
      reset();
      lastNow = now;
      last = null;
    }
    if (last != null && sampleTime <= last.time() + 1e-9) return still;
    frames.addLast(new Frame(sampleTime, vx, vy, yaw));
    lastReceipt = now;
    double from = sampleTime - WINDOW_SECONDS;
    while (frames.size() > 2) {
      var iterator = frames.iterator();
      iterator.next();
      if (iterator.next().time() > from) break;
      frames.removeFirst();
    }
    if (frames.size() > 64) { reset(); return false; }
    if (frames.getFirst().time() > from + 1e-9) { still = false; quietSince = Double.NaN; return false; }
    double sx = 0, sy = 0, sw = 0;
    Frame before = null;
    for (Frame frame : frames) {
      if (before != null) {
        double start = Math.max(from, before.time());
        double dt = frame.time() - start;
        if (dt > 0) {
          double fraction = (start - before.time()) / (frame.time() - before.time());
          double ax = before.vx() + fraction * (frame.vx() - before.vx());
          double ay = before.vy() + fraction * (frame.vy() - before.vy());
          double aw = before.yaw() + fraction * (frame.yaw() - before.yaw());
          sx += .5 * (ax + frame.vx()) * dt;
          sy += .5 * (ay + frame.vy()) * dt;
          sw += .5 * (aw + frame.yaw()) * dt;
        }
      }
      before = frame;
    }
    boolean candidate = Math.hypot(sx, sy) / WINDOW_SECONDS <= MAX_MEAN_SPEED_MPS
        && Math.abs(sw) / WINDOW_SECONDS <= MAX_MEAN_YAW_RADPS;
    if (!candidate) { still = false; quietSince = Double.NaN; return false; }
    if (!Double.isFinite(quietSince)) quietSince = sampleTime;
    // A reversing chassis passes briefly through zero signed mean. It is not proof of rest.
    still = sampleTime - quietSince >= WINDOW_SECONDS - 1e-9;
    return still;
  }
}
