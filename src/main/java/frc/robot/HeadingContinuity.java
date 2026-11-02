package frc.robot;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.NoSuchFileException;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.util.OptionalDouble;
import java.util.Properties;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.Executor;
import java.util.concurrent.Executors;
import java.util.function.BooleanSupplier;
import org.wpilib.framework.RobotBase;

/** One-shot, same-OS-boot field-to-gyro handoff for an explicitly requested disabled deployment. */
final class HeadingContinuity {
  static final double MAX_RESTART_GAP_S = 120;
  static final String NT = "/Catalyst/Numbers/Heading/";
  record Saved(String bootId, double capturedAt, double offsetRad, double rawRad, double fieldRad,
      double gyroUptime, String targetCommit, String nonce) {}
  record Frame(double now, double nativeTime, double fieldRad, double rawRad, double gyroUptime,
      boolean fresh, boolean gyroReset) {}
  @FunctionalInterface interface AtomicMove { void move(Path from, Path to) throws IOException; }

  private final Path file;
  private final String bootId, expectedCommit;
  private final Executor executor;
  private final BooleanSupplier disabled;
  private final AtomicMove atomicMove;
  /** Only atomic publication/revocation use this lock. Temp-file IO and fsync never hold it. */
  private final Object publicationLock = new Object();
  private boolean published;
  private Saved loaded;
  private CompletableFuture<String> checkpoint;
  private long checkpointGeneration;
  private boolean startupPending = true;
  private volatile boolean referenced;
  private volatile long generation;
  private double captureAfterNativeTime = Double.NEGATIVE_INFINITY;
  private double lastIntentAt = Double.NEGATIVE_INFINITY;
  private String lastRequest = "", acknowledgment = "";
  private volatile String status = "No known field heading; use a camera, auto start mark or driver reset";

  static HeadingContinuity forRobot() {
    if (RobotBase.isSimulation())
      return new HeadingContinuity(null, "", BuildInfo.COMMIT, Runnable::run, () -> false);
    String boot = "";
    try { boot = Files.readString(Path.of("/proc/sys/kernel/random/boot_id")).strip(); }
    catch (IOException | RuntimeException ignored) { /* Missing boot identity forbids restoration. */ }
    Executor worker = Executors.newSingleThreadExecutor(r -> {
      Thread thread = new Thread(r, "numbers-heading-store"); thread.setDaemon(true); return thread;
    });
    return new HeadingContinuity(Path.of(System.getProperty("user.dir"), "numbers-heading-restart.properties"),
        boot, BuildInfo.COMMIT, worker, () -> !org.wpilib.driverstation.RobotState.isEnabled());
  }

  HeadingContinuity(Path file, String bootId, String expectedCommit, Executor executor, BooleanSupplier disabled) {
    this(file, bootId, expectedCommit, executor, disabled,
        (from, to) -> Files.move(from, to, StandardCopyOption.REPLACE_EXISTING, StandardCopyOption.ATOMIC_MOVE));
  }

  HeadingContinuity(Path file, String bootId, String expectedCommit, Executor executor,
      BooleanSupplier disabled, AtomicMove atomicMove) {
    this.file = file; this.bootId = bootId; this.expectedCommit = expectedCommit;
    this.executor = executor; this.disabled = disabled;
    this.atomicMove = atomicMove;
    if (file != null) {
      try {
        // One small startup transaction, before robot control exists. Claim the intent BEFORE
        // reading it: authority changes, enable and a second crash cannot leave it replayable.
        Path consumed = file.resolveSibling(file.getFileName() + ".consumed");
        atomicMove.move(file, consumed);
        loaded = read(consumed);
      }
      catch (IOException | RuntimeException ignored) { loaded = null; }
    }
  }

  static OptionalDouble restore(Saved saved, String bootId, String expectedCommit, Frame current) {
    if (saved == null || bootId == null || bootId.isBlank() || !bootId.equals(saved.bootId())
        || !expectedCommit.equals(saved.targetCommit()) || !validToken(saved.nonce() + ":" + saved.targetCommit())
        || !valid(current) || current.gyroReset() || !Double.isFinite(saved.capturedAt())
        || !Double.isFinite(saved.offsetRad()) || !Double.isFinite(saved.rawRad()) || !Double.isFinite(saved.fieldRad())
        || Math.abs(wrap(saved.fieldRad() - saved.rawRad() - saved.offsetRad())) > 1e-9
        || !Double.isFinite(saved.gyroUptime()) || saved.gyroUptime() < 0 || saved.gyroUptime() > 255)
      return OptionalDouble.empty();
    double elapsed = current.now() - saved.capturedAt();
    // Uptime saturates at255s. A shorter gap and uptime greater than the whole gap prove that
    // the Pigeon already existed at capture, including when both readings are saturated.
    if (elapsed < 0 || elapsed > MAX_RESTART_GAP_S || current.gyroUptime() <= elapsed + .5
        || Math.abs(current.gyroUptime() - Math.min(255, saved.gyroUptime() + elapsed)) > .75)
      return OptionalDouble.empty();
    return OptionalDouble.of(wrap(current.rawRad() + saved.offsetRad()));
  }

  /** The constructor already consumed the intent; no control-loop disk IO occurs here. */
  OptionalDouble tryRestore(Frame frame) {
    if (!startupPending) return OptionalDouble.empty();
    if (!disabled.getAsBoolean()) { startupPending = false; loaded = null; return OptionalDouble.empty(); }
    if (!valid(frame)) return OptionalDouble.empty();
    startupPending = false;
    OptionalDouble result = restore(loaded, bootId, expectedCommit, frame);
    loaded = null;
    if (result.isPresent()) { referenced = true; status = "Restored one-shot same-boot field-to-gyro offset"; }
    else status = "Heading handoff rejected; use a camera, auto start mark or driver reset";
    return result;
  }

  void authoritative(String source, double nativeTime) {
    synchronized (publicationLock) {
      startupPending = false; loaded = null; generation++;
      acknowledgment = ""; referenced = false;
      if (!revokePublished()) return;
      referenced = true; captureAfterNativeTime = nativeTime;
      status = "Field heading established by " + source;
    }
  }

  void invalidate() {
    synchronized (publicationLock) {
      startupPending = false; loaded = null; generation++; referenced = false; acknowledgment = "";
      if (revokePublished())
        status = "Gyro reset; a camera, auto start mark or driver reset must establish field heading";
    }
  }

  /** Exceptional reference/reset event only; remove the durable intent before accepting a new basis. */
  private boolean revokePublished() {
    if (!published) return true;
    try {
      atomicMove.move(file, file.resolveSibling(file.getFileName() + ".revoked"));
      published = false;
      return true;
    } catch (NoSuchFileException ignored) {
      published = false;
      return true;
    } catch (IOException | RuntimeException error) {
      status = "Heading handoff revocation failed; new reference cannot be checkpointed";
      return false;
    }
  }

  /** Exactly one bounded nonce+target string is the protocol; unchanged requests are not replayed. */
  void request(String token, Frame frame) {
    if (checkpoint != null && checkpoint.isDone()) {
      acknowledgment = referenced && generation == checkpointGeneration && disabled.getAsBoolean()
          && valid(frame) && !frame.gyroReset() ? checkpoint.getNow("") : "";
      checkpoint = null;
    }
    if (token == null || token.isEmpty() || token.equals(lastRequest) || checkpoint != null) return;
    lastRequest = token; acknowledgment = "";
    if (!validToken(token) || !referenced || !disabled.getAsBoolean() || !valid(frame) || frame.gyroReset()
        || frame.nativeTime() <= captureAfterNativeTime || frame.now() - lastIntentAt < 1
        || file == null || bootId.isBlank()) {
      status = "Heading checkpoint refused: need valid request, known reference and fresh disabled gyro/odometry";
      return;
    }
    lastIntentAt = frame.now();
    String[] parts = token.split(":");
    Saved saved = new Saved(bootId, frame.now(), wrap(frame.fieldRad() - frame.rawRad()),
        frame.rawRad(), frame.fieldRad(), frame.gyroUptime(), parts[1], parts[0]);
    long version = generation;
    checkpointGeneration = version;
    BooleanSupplier permitted = () -> disabled.getAsBoolean() && referenced && generation == version;
    checkpoint = CompletableFuture.supplyAsync(() -> {
      try {
        if (!permitted.getAsBoolean() || !write(saved, permitted)) return "";
        return token;
      } catch (IOException | RuntimeException error) {
        status = "Heading checkpoint save failed: " + error.getClass().getSimpleName(); return "";
      }
    }, executor);
  }

  static boolean validToken(String token) {
    return token != null && token.length() == 73 && token.matches("[0-9a-f]{32}:[0-9a-f]{40}");
  }
  private static boolean valid(Frame frame) {
    return frame.fresh() && Double.isFinite(frame.now()) && Double.isFinite(frame.nativeTime())
        && Double.isFinite(frame.fieldRad()) && Double.isFinite(frame.rawRad())
        && Double.isFinite(frame.gyroUptime()) && frame.gyroUptime() >= 0 && frame.gyroUptime() <= 255;
  }

  static Saved read(Path path) throws IOException {
    Properties values = new Properties();
    try (var input = Files.newInputStream(path)) { values.load(input); }
    if (!"1".equals(values.getProperty("revision"))) throw new IOException("unsupported heading record");
    return new Saved(values.getProperty("bootId", ""), Double.parseDouble(values.getProperty("capturedAt")),
        Double.parseDouble(values.getProperty("offsetRad")), Double.parseDouble(values.getProperty("rawRad")),
        Double.parseDouble(values.getProperty("fieldRad")), Double.parseDouble(values.getProperty("gyroUptime")),
        values.getProperty("targetCommit", ""), values.getProperty("nonce", ""));
  }

  private boolean write(Saved saved, BooleanSupplier permitted) throws IOException {
    Properties values = new Properties();
    values.setProperty("revision", "1"); values.setProperty("bootId", saved.bootId());
    values.setProperty("capturedAt", Double.toString(saved.capturedAt()));
    values.setProperty("offsetRad", Double.toString(saved.offsetRad()));
    values.setProperty("rawRad", Double.toString(saved.rawRad()));
    values.setProperty("fieldRad", Double.toString(saved.fieldRad()));
    values.setProperty("gyroUptime", Double.toString(saved.gyroUptime()));
    values.setProperty("targetCommit", saved.targetCommit()); values.setProperty("nonce", saved.nonce());
    Files.createDirectories(file.toAbsolutePath().getParent());
    Path next = file.resolveSibling(file.getFileName() + ".tmp");
    try (var output = new java.io.FileOutputStream(next.toFile())) {
      values.store(output, "One-shot disabled deploy intent; not calibration or an absolute position");
      output.getFD().sync();
    }
    synchronized (publicationLock) {
      // Authority changes take this same lock. Either they invalidate this generation first,
      // or they see published=true and revoke the completed rename before becoming eligible.
      if (!permitted.getAsBoolean()) return false;
      atomicMove.move(next, file);
      published = true;
      status = "Disabled heading checkpoint saved for " + saved.targetCommit();
      return true;
    }
  }

  static double wrap(double angle) { return Math.atan2(Math.sin(angle), Math.cos(angle)); }
  String status() { return status; }
  String acknowledgment() { return acknowledgment; }
  boolean referenced() { return referenced; }
}
