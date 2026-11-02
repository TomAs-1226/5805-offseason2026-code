package frc.robot;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.concurrent.atomic.AtomicBoolean;
import org.junit.jupiter.api.Test;

class AdvisoryPreflightTest {
  @Test
  void successfulDiagnosticRunsOnce() {
    AtomicBoolean ran = new AtomicBoolean();
    ArrayList<String> lines = new ArrayList<>();
    AdvisoryPreflight.run(() -> ran.set(true), lines::add);
    assertTrue(ran.get());
    assertTrue(lines.isEmpty());
  }

  @Test
  void diagnosticFailureCannotAbortTheCaller() {
    for (Throwable failure : new Throwable[] {
        new IllegalStateException("unavailable telemetry"), new NoClassDefFoundError("diagnostic")}) {
      ArrayList<String> lines = new ArrayList<>();
      AtomicBoolean continued = new AtomicBoolean();
      assertDoesNotThrow(() -> {
        AdvisoryPreflight.run(() -> {
          if (failure instanceof RuntimeException runtime) throw runtime;
          throw (LinkageError) failure;
        }, lines::add);
        continued.set(true);
      });
      assertTrue(continued.get());
      assertEquals(1, lines.size());
      assertTrue(lines.getFirst().contains("startup and enable continue independently"));
    }
  }
}
