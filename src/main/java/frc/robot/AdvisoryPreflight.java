package frc.robot;

import frc.lib.catalyst.util.Preflight;
import java.util.function.Consumer;

/** Diagnostic reporting only: a failed check must never abort robot startup or control a mode. */
final class AdvisoryPreflight {
  private AdvisoryPreflight() {}

  static void run() {
    run(() -> Preflight.run().printToConsole(), System.out::println);
  }

  static void run(Runnable diagnostic, Consumer<String> output) {
    try {
      diagnostic.run();
    } catch (RuntimeException | LinkageError failure) {
      output.accept("[Numbers] Advisory systems check unavailable ("
          + failure.getClass().getSimpleName() + "); startup and enable continue independently.");
    }
  }
}
