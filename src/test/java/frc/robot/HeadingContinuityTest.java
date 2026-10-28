package frc.robot;

import static org.junit.jupiter.api.Assertions.*;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.util.ArrayList;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

class HeadingContinuityTest {
  private static final String COMMIT = "1".repeat(40), NONCE = "a".repeat(32), TOKEN = NONCE + ":" + COMMIT;
  @TempDir Path folder;
  private static HeadingContinuity.Frame frame(double now, double field, double raw, double uptime) {
    return new HeadingContinuity.Frame(now, now, field, raw, uptime, true, false);
  }
  private HeadingContinuity state(Path file, String boot, String commit) {
    return new HeadingContinuity(file, boot, commit, Runnable::run, () -> true);
  }
  private static void checkpoint(HeadingContinuity state, HeadingContinuity.Frame frame) {
    state.request(TOKEN, frame); state.request(TOKEN, frame);
    assertEquals(TOKEN, state.acknowledgment(), state.status());
  }
  private static HeadingContinuity.Saved saved(double now, double offset, double uptime) {
    return new HeadingContinuity.Saved("boot-A", now, offset, .4, .4 + offset, uptime, COMMIT, NONCE);
  }

  @Test void sameBootDeployRestoresCurrentRawPlusOffsetAndConsumesTheIntentBeforeApplying() throws Exception {
    Path file = folder.resolve("heading");
    var first = state(file, "boot-A", COMMIT);
    first.authoritative("VISION", 99);
    checkpoint(first, frame(100, Math.toRadians(179), Math.toRadians(-179), 255));
    assertEquals(Math.toRadians(-2), HeadingContinuity.read(file).offsetRad(), 1e-12);
    var second = state(file, "boot-A", COMMIT);
    assertEquals(Math.toRadians(-151), second.tryRestore(frame(110, 0, Math.toRadians(-149), 255))
        .orElseThrow(), 1e-12, "physical movement between programs survives; fixed field angles do not");
    assertTrue(second.referenced());
    assertFalse(Files.exists(file), "consume on disk BEFORE applying the recovered heading");
    assertTrue(Files.exists(folder.resolve("heading.consumed")));
    assertTrue(state(file, "boot-A", COMMIT).tryRestore(frame(111, 0, 0, 255)).isEmpty(),
        "arbitrary later crashes cannot replay the previous deployment's intent");
  }

  @Test void blueRedCameraAutoAndDriverReferencesUseTheSameOffsetWithoutAllianceStartupRotation() {
    for (String source : new String[] {"VISION", "AUTO START", "DRIVER RESET"}) {
      for (double field : new double[] {0, Math.PI}) {
        Path file = folder.resolve(source + field);
        var first = state(file, "boot-A", COMMIT); first.authoritative(source, 99);
        checkpoint(first, frame(100, field, .7, 100));
        assertEquals(HeadingContinuity.wrap(field + .3),
            state(file, "boot-A", COMMIT).tryRestore(frame(102, -2, 1, 102)).orElseThrow(), 1e-12);
      }
    }
  }

  @Test void bootTargetNonceExpiryMissingAndNonfiniteEvidenceCannotRestore() throws Exception {
    var saved = saved(100, .5, 255);
    assertTrue(HeadingContinuity.restore(saved, "boot-B", COMMIT, frame(110, 0, .3, 255)).isEmpty());
    assertTrue(HeadingContinuity.restore(saved, "", COMMIT, frame(110, 0, .3, 255)).isEmpty());
    assertTrue(HeadingContinuity.restore(saved, "boot-A", "2".repeat(40), frame(110, 0, .3, 255)).isEmpty());
    assertTrue(HeadingContinuity.restore(saved, "boot-A", COMMIT, frame(221, 0, .3, 255)).isEmpty());
    assertTrue(HeadingContinuity.restore(saved, "boot-A", COMMIT, frame(99, 0, .3, 255)).isEmpty());
    assertTrue(HeadingContinuity.restore(saved, "boot-A", COMMIT, frame(110, 0, Double.NaN, 255)).isEmpty());
    assertTrue(HeadingContinuity.restore(null, "boot-A", COMMIT, frame(110, 0, .3, 255)).isEmpty());
    var malformed = new HeadingContinuity.Saved("boot-A", 100, .5, .4, .9, 255, COMMIT, "bad-nonce");
    assertTrue(HeadingContinuity.restore(malformed, "boot-A", COMMIT, frame(110, 0, .3, 255)).isEmpty());
    var missing = state(folder.resolve("absent"), "boot-A", COMMIT);
    assertTrue(missing.tryRestore(frame(110, 0, .3, 255)).isEmpty()); assertFalse(missing.referenced());
    Files.writeString(folder.resolve("bad"), "revision=1\noffsetRad=NaN");
    assertTrue(state(folder.resolve("bad"), "boot-A", COMMIT).tryRestore(frame(110, 0, .3, 255)).isEmpty());
  }

  @Test void gyroRebootResetFlagStaleReadOrUptimeMismatchForbidRestoration() {
    var saved = saved(100, .5, 255);
    assertTrue(HeadingContinuity.restore(saved, "boot-A", COMMIT, frame(110, 0, .3, 5)).isEmpty());
    assertTrue(HeadingContinuity.restore(saved, "boot-A", COMMIT,
        new HeadingContinuity.Frame(110, 110, 0, .3, 255, true, true)).isEmpty());
    assertTrue(HeadingContinuity.restore(saved, "boot-A", COMMIT,
        new HeadingContinuity.Frame(110, 110, 0, .3, 255, false, false)).isEmpty());
    assertTrue(HeadingContinuity.restore(saved(100, .5, 100), "boot-A", COMMIT,
        frame(110, 0, .3, 109)).isEmpty());
    assertTrue(HeadingContinuity.restore(saved(100, .5, .2), "boot-A", COMMIT,
        frame(110, 0, .3, 10.2)).isEmpty(), "a very recent boot cannot prove pre-capture gyro continuity");
  }

  @Test void newerAuthoritativeReferenceWinsAndOldNativeFramesCannotBeCheckpointed() {
    Path file = folder.resolve("heading");
    var first = state(file, "boot-A", COMMIT); first.authoritative("VISION", 99);
    checkpoint(first, frame(100, 1, .5, 100));
    var second = state(file, "boot-A", COMMIT); second.authoritative("AUTO START", 101);
    assertTrue(second.tryRestore(frame(102, Math.PI, .6, 102)).isEmpty());
    second.request(TOKEN, frame(101, 1, .5, 101)); assertEquals("", second.acknowledgment());
    second.request("b".repeat(32) + ":" + COMMIT, frame(101.02, Math.PI, .7, 101.02));
    second.request("b".repeat(32) + ":" + COMMIT, frame(101.02, Math.PI, .7, 101.02));
    assertFalse(second.acknowledgment().isEmpty());
    assertEquals(HeadingContinuity.wrap(Math.PI + .2),
        state(file, "boot-A", COMMIT).tryRestore(frame(103, 0, .9, 103)).orElseThrow(), 1e-12);
  }

  @Test void enabledDriverResetCannotCauseOldDeploymentIntentToBeReusedAfterAnotherCrash() {
    Path file = folder.resolve("heading");
    var first = state(file, "boot-A", COMMIT); first.authoritative("VISION", 99);
    checkpoint(first, frame(100, 1, .5, 100));
    AtomicBoolean disabled = new AtomicBoolean(true);
    var second = new HeadingContinuity(file, "boot-A", COMMIT, Runnable::run, disabled::get);
    assertTrue(second.tryRestore(frame(102, 0, .6, 102)).isPresent());
    disabled.set(false); second.authoritative("DRIVER RESET", 103);
    second.request("b".repeat(32) + ":" + COMMIT, frame(104, Math.PI, .8, 104));
    assertTrue(second.acknowledgment().isEmpty());
    assertTrue(state(file, "boot-A", COMMIT).tryRestore(frame(105, 0, .9, 105)).isEmpty());
  }

  @Test void writesAreAsyncDisabledOnlyBoundedAndAckRequiresSuccessfulAtomicReplacement() throws Exception {
    Path file = folder.resolve("heading"); var jobs = new ArrayList<Runnable>();
    AtomicBoolean disabled = new AtomicBoolean(true);
    var state = new HeadingContinuity(file, "boot-A", COMMIT, jobs::add, disabled::get);
    state.authoritative("VISION", 99); state.request(TOKEN, frame(100, 1, .5, 100));
    assertEquals(1, jobs.size()); assertEquals("", state.acknowledgment()); assertFalse(Files.exists(file));
    state.request("b".repeat(32) + ":" + COMMIT, frame(100.02, 1, .5, 100.02));
    assertEquals(1, jobs.size(), "only one checkpoint can be in flight");
    disabled.set(false); jobs.removeFirst().run(); state.request("", frame(100.04, 1, .5, 100.04));
    assertEquals("", state.acknowledgment()); assertFalse(Files.exists(file));
    disabled.set(true); String next = "c".repeat(32) + ":" + COMMIT;
    state.request(next, frame(102, 1, .5, 102)); jobs.removeFirst().run();
    state.request(next, frame(102.02, 1, .5, 102.02));
    assertEquals(next, state.acknowledgment()); assertTrue(Files.exists(file));
    assertFalse(Files.exists(folder.resolve("heading.tmp")));
    assertEquals("c".repeat(32), HeadingContinuity.read(file).nonce());
  }

  @Test void constructorConsumesBeforeAnyNativeFrameAuthorityOrEnableAndNeverRestoresLate() {
    Path file = folder.resolve("heading"); var first = state(file, "boot-A", COMMIT);
    first.authoritative("VISION", 99); checkpoint(first, frame(100, 1, .5, 100));
    var jobs = new ArrayList<Runnable>(); AtomicBoolean disabled = new AtomicBoolean(true);
    var second = new HeadingContinuity(file, "boot-A", COMMIT, jobs::add, disabled::get);
    assertFalse(Files.exists(file), "source is absent immediately on constructor return");
    assertTrue(jobs.isEmpty(), "startup consumption is complete before the control loop exists");
    disabled.set(false);
    assertTrue(second.tryRestore(frame(102.02, 0, .7, 102.02)).isEmpty());
    disabled.set(true);
    assertTrue(second.tryRestore(frame(103, 0, .8, 103)).isEmpty(), "no late heading jump after enable");
    assertTrue(state(file, "boot-A", COMMIT).tryRestore(frame(104, 0, .9, 104)).isEmpty(),
        "another crash before a first native frame cannot replay the old intent");
  }

  @Test void newerCameraOrDriverAuthorityBeforeFirstFrameCannotLeaveOldIntentForAnotherCrash() {
    for (String source : new String[] {"VISION", "DRIVER RESET"}) {
      Path file = folder.resolve(source); var first = state(file, "boot-A", COMMIT);
      first.authoritative("VISION", 99); checkpoint(first, frame(100, 1, .5, 100));
      var second = state(file, "boot-A", COMMIT);
      assertFalse(Files.exists(file));
      second.authoritative(source, 101);
      assertTrue(second.tryRestore(frame(102, 2, .6, 102)).isEmpty());
      assertTrue(state(file, "boot-A", COMMIT).tryRestore(frame(103, 0, .7, 103)).isEmpty());
    }
  }

  @Test void malformedRequestUnknownReferenceAndFailedSaveNeverAck() throws Exception {
    Path file = folder.resolve("heading"); var state = state(file, "boot-A", COMMIT);
    state.request(TOKEN, frame(100, 1, .5, 100)); state.request(TOKEN, frame(100, 1, .5, 100));
    assertEquals("", state.acknowledgment()); assertFalse(Files.exists(file));
    state.authoritative("VISION", 100);
    for (String bad : new String[] {"", "bad", "a".repeat(1000), "z".repeat(32) + ":" + COMMIT}) {
      state.request(bad, frame(101, 1, .5, 101)); assertEquals("", state.acknowledgment());
    }
    Path parent = folder.resolve("not-a-directory"); Files.writeString(parent, "preserved");
    var failed = state(parent.resolve("heading"), "boot-A", COMMIT); failed.authoritative("VISION", 99);
    failed.request(TOKEN, frame(100, 1, .5, 100)); failed.request(TOKEN, frame(100, 1, .5, 100));
    assertEquals("", failed.acknowledgment()); assertTrue(failed.status().contains("save failed"));
    assertEquals("preserved", Files.readString(parent));
  }

  @Test void referenceOrGyroResetAfterAcknowledgmentDurablyRevokesThePublishedIntent() {
    for (String change : new String[] {"VISION", "DRIVER RESET", "GYRO RESET"}) {
      Path file = folder.resolve(change); var first = state(file, "boot-A", COMMIT);
      first.authoritative("VISION", 99); checkpoint(first, frame(100, 1, .5, 255));
      assertTrue(Files.exists(file));
      if (change.equals("GYRO RESET")) first.invalidate();
      else first.authoritative(change, 101);
      assertEquals("", first.acknowledgment());
      assertFalse(Files.exists(file), "reference change must revoke on disk before returning");
      assertTrue(state(file, "boot-A", COMMIT).tryRestore(frame(102, 0, .7, 255)).isEmpty(),
          "same boot, valid uptime and matching target cannot replay the revoked offset");
    }
  }

  @Test void generationChangeBeforeWorkerPublicationCannotPublishTheOldCheckpoint() {
    Path file = folder.resolve("heading"); var jobs = new ArrayList<Runnable>();
    var state = new HeadingContinuity(file, "boot-A", COMMIT, jobs::add, () -> true);
    state.authoritative("VISION", 99); state.request(TOKEN, frame(100, 1, .5, 255));
    state.authoritative("DRIVER RESET", 101);
    jobs.removeFirst().run(); state.request("", frame(102, 2, .7, 255));
    assertEquals("", state.acknowledgment());
    assertFalse(Files.exists(file));
  }

  @Test void authorityArrivingAfterFinalPermissionCheckCannotSlipBetweenPublicationAndRevocation() throws Exception {
    Path file = folder.resolve("heading");
    var instance = new AtomicReference<HeadingContinuity>();
    var transition = new AtomicReference<Thread>();
    var attempted = new CountDownLatch(1); var finished = new CountDownLatch(1);
    var injected = new AtomicBoolean();
    HeadingContinuity.AtomicMove move = (from, to) -> {
      if (from.getFileName().toString().endsWith(".tmp") && injected.compareAndSet(false, true)) {
        // This callback is exactly at the atomic rename, AFTER the worker's final permitted check.
        Thread changing = new Thread(() -> {
          attempted.countDown();
          try { instance.get().authoritative("DRIVER RESET", 101); }
          finally { finished.countDown(); }
        });
        transition.set(changing); changing.start();
        try {
          assertTrue(attempted.await(2, TimeUnit.SECONDS));
          assertFalse(finished.await(30, TimeUnit.MILLISECONDS),
              "authority must wait for the short atomic-publication transaction");
        } catch (InterruptedException error) {
          Thread.currentThread().interrupt(); throw new java.io.IOException(error);
        }
      }
      Files.move(from, to, StandardCopyOption.REPLACE_EXISTING, StandardCopyOption.ATOMIC_MOVE);
    };
    var first = new HeadingContinuity(file, "boot-A", COMMIT, Runnable::run, () -> true, move);
    instance.set(first); first.authoritative("VISION", 99);
    first.request(TOKEN, frame(100, 1, .5, 255));
    assertTrue(finished.await(2, TimeUnit.SECONDS)); transition.get().join(2000);
    first.request("", frame(102, 2, .7, 255));
    assertTrue(first.referenced(), "the new driver reference remains eligible after durable revocation");
    assertEquals("", first.acknowledgment(), "the completed old worker cannot acknowledge a newer basis");
    assertFalse(Files.exists(file));
    assertTrue(state(file, "boot-A", COMMIT).tryRestore(frame(103, 0, .8, 255)).isEmpty());
  }
}
