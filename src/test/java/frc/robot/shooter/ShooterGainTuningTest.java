package frc.robot.shooter;

import static org.junit.jupiter.api.Assertions.*;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.CompletableFuture;
import org.junit.jupiter.api.Test;

class ShooterGainTuningTest {
  private static final ShooterGainTuning.Gains BASE = new ShooterGainTuning.Gains(3, 6.4, .13);
  @Test void requestsWhileEnabledAreDeferredAndOnlyAcknowledgedValuesBecomeApplied() {
    List<CompletableFuture<ShooterGainTuning.Result>> replies = new ArrayList<>();
    ShooterGainTuning tuning = new ShooterGainTuning(g -> {
      var reply = new CompletableFuture<ShooterGainTuning.Result>(); replies.add(reply); return reply;
    });
    tuning.update(BASE, false, 0);
    tuning.update(BASE, false, 10);
    assertEquals(0, replies.size());
    assertTrue(tuning.pending());
    assertNull(tuning.applied());
    tuning.update(BASE, true, 10.1);
    assertEquals(1, replies.size());
    assertNull(tuning.applied());
    replies.get(0).complete(new ShooterGainTuning.Result(true, ""));
    tuning.update(BASE, true, 10.2);
    assertEquals(BASE, tuning.applied());
    assertFalse(tuning.pending());
    var edited = new ShooterGainTuning.Gains(2, 5, .2);
    tuning.update(edited, false, 20);
    tuning.update(edited, false, 21);
    assertEquals(BASE, tuning.applied());
    assertEquals(1, replies.size());
    assertTrue(tuning.pending());
    tuning.update(edited, true, 22);
    assertEquals(2, replies.size());
  }

  @Test void aRejectedWriteIsVisibleAndRetriedNoFasterThanTwoSeconds() {
    int[] calls = {0};
    ShooterGainTuning tuning = new ShooterGainTuning(g -> CompletableFuture.completedFuture(
        ++calls[0] == 1 ? new ShooterGainTuning.Result(false, "RxTimeout")
            : new ShooterGainTuning.Result(true, "")));
    tuning.update(BASE, true, 0);
    tuning.update(BASE, true, .3);
    tuning.update(BASE, true, .4);
    assertEquals("RxTimeout", tuning.error());
    assertNull(tuning.applied());
    for (int i=0; i<100; i++) tuning.update(BASE, true, .5 + i*.01);
    assertEquals(1, calls[0]);
    tuning.update(BASE, false, 3);
    assertEquals(1, calls[0], "retry never starts enabled");
    tuning.update(BASE, true, 3.1);
    tuning.update(BASE, true, 3.2);
    assertEquals(2, calls[0]);
    assertEquals(BASE, tuning.applied());
    assertEquals("", tuning.error());
  }

  @Test void latestEditIsCoalescedWhileAWriteIsInFlight() {
    List<ShooterGainTuning.Gains> sent = new ArrayList<>();
    var first = new CompletableFuture<ShooterGainTuning.Result>();
    ShooterGainTuning tuning = new ShooterGainTuning(g -> { sent.add(g); return first; });
    tuning.update(BASE, true, 0);
    tuning.update(BASE, true, .3);
    var second = new ShooterGainTuning.Gains(2, 6.4, .13);
    var latest = new ShooterGainTuning.Gains(1, 6.4, .13);
    tuning.update(second, true, .4);
    tuning.update(latest, true, .5);
    assertEquals(List.of(BASE), sent);
    first.complete(new ShooterGainTuning.Result(true, ""));
    tuning.update(latest, true, .6);
    assertEquals(BASE, tuning.applied());
    tuning.update(latest, true, 3);
    assertEquals(List.of(BASE, latest), sent);
  }

  @Test void simulationKeepsItsVoltageBaselineAndConvertsAmpChanges() {
    var baseline = BASE.voltageSimulation();
    assertEquals(ShooterConfig.SIM_KP_VOLTS, baseline.kp(), 1e-12);
    assertEquals(ShooterConfig.SIM_KS_VOLTS, baseline.ks(), 1e-12);
    assertEquals(ShooterConfig.SIM_KV_VOLTS, baseline.kv(), 1e-12);
    var tuned = new ShooterGainTuning.Gains(4, 7.4, .23).voltageSimulation();
    assertEquals(baseline.kp()+12.0/366.0, tuned.kp(), 1e-12);
    assertEquals(baseline.ks()+12.0/366.0, tuned.ks(), 1e-12);
    assertEquals(baseline.kv()+.1*12.0/366.0, tuned.kv(), 1e-12);
    assertEquals(BASE, ShooterGainTuning.Gains.safe(Double.NaN, Double.POSITIVE_INFINITY, Double.NaN));
    assertEquals(new ShooterGainTuning.Gains(14, 0, 1), ShooterGainTuning.Gains.safe(200, -5, 20));
  }
}
