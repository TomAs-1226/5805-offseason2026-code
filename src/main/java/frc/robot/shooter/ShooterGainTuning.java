package frc.robot.shooter;

import java.util.concurrent.CompletableFuture;
import java.util.function.Function;

/** Disabled-only asynchronous gain lifecycle. A rejected write never becomes an applied value. */
public final class ShooterGainTuning {
  public static final String KP_KEY = "/Catalyst/Numbers/Shooter/KpAmpsPerRps";
  public static final String KS_KEY = "/Catalyst/Numbers/Shooter/KsAmps";
  public static final String KV_KEY = "/Catalyst/Numbers/Shooter/KvAmpsPerRps";
  public record Gains(double kp, double ks, double kv) {
    public static Gains safe(double kp, double ks, double kv) {
      return new Gains(bound(kp, 14.0, ShooterConfig.KP), bound(ks, 40.0, ShooterConfig.KS),
          bound(kv, 1.0, ShooterConfig.KV));
    }
    private static double bound(double value, double max, double fallback) {
      return Double.isFinite(value) ? Math.clamp(value, 0.0, max) : fallback;
    }
    /** Preserve the inherited sim baseline; convert changes in amp gains into voltage changes. */
    public Gains voltageSimulation() {
      double resistance = 12.0 / 366.0;
      return new Gains(Math.max(0.0, ShooterConfig.SIM_KP_VOLTS + (kp - ShooterConfig.KP) * resistance),
          Math.max(0.0, ShooterConfig.SIM_KS_VOLTS + (ks - ShooterConfig.KS) * resistance),
          Math.max(0.0, ShooterConfig.SIM_KV_VOLTS + (kv - ShooterConfig.KV) * resistance));
    }
  }
  public record Result(boolean ok, String error) {}
  private final Function<Gains, CompletableFuture<Result>> submit;
  private Gains desired;
  private Gains applied;
  private Gains inFlight;
  private CompletableFuture<Result> future;
  private double changedAt;
  private double nextAttempt = Double.NEGATIVE_INFINITY;
  private String error = "";
  private int attempts;

  public ShooterGainTuning(Function<Gains, CompletableFuture<Result>> submit) { this.submit = submit; }

  public void update(Gains requested, boolean disabled, double now) {
    if (future != null && future.isDone()) {
      try {
        Result result = future.join();
        if (result.ok()) { applied = inFlight; error = ""; }
        else error = result.error();
      } catch (RuntimeException e) {
        error = "Gain application failed: " + e.getMessage();
      }
      future = null;
      // Never flood an absent device. Retry at most once per two seconds, only disabled.
      nextAttempt = now + 2.0;
    }
    if (!requested.equals(desired)) {
      desired = requested;
      changedAt = now;
      nextAttempt = Math.max(nextAttempt, now + 0.25);
    }
    if (!disabled || future != null || desired.equals(applied) || now < nextAttempt
        || now - changedAt < 0.25) return;
    inFlight = desired;
    attempts++;
    try { future = submit.apply(inFlight); }
    catch (RuntimeException e) {
      error = "Could not schedule gains: " + e.getMessage();
      nextAttempt = now + 2.0;
    }
  }
  public boolean pending() { return desired != null && !desired.equals(applied); }
  public Gains applied() { return applied; }
  public String error() { return error; }
  public int attempts() { return attempts; }
}
