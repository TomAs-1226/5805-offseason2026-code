package frc.robot;

import frc.robot.shooter.ShooterConfig;
import frc.robot.shooter.ShooterGainTuning;
import frc.robot.managers.HopperManager;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.nio.file.AtomicMoveNotSupportedException;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Properties;
import org.wpilib.framework.RobotBase;
import org.wpilib.networktables.NetworkTableInstance;

/** Small explicit shot/intake allowlist; never stores calibration, DS overrides or setup requests. */
final class NumbersTuning {
  record Number(String key, double fallback, double min, double max) {
    double safe(double value) {
      return Double.isFinite(value) ? Math.clamp(value, min, max) : fallback;
    }
  }
  private static final String REVISION = "TUNING_REVISION";
  static final List<Number> SETTINGS = List.of(
      new Number(ShooterConfig.RPM_TRIM_KEY, 1.0, 0.7, 1.4),
      new Number(ShooterConfig.HOOD_OFFSET_KEY, 0.0, -5.0, 5.0),
      new Number(ShooterConfig.NEAR_RPM_TRIM_KEY, 1.0, 0.7, 1.4),
      new Number(ShooterConfig.FAR_RPM_TRIM_KEY, 1.0, 0.7, 1.4),
      new Number(ShooterConfig.SCORE_RPM_TRIM_KEY, ShooterConfig.DEFAULT_SCORE_RPM_TRIM, 0.7, 1.4),
      new Number(ShooterConfig.SCORE_RPM_OFFSET_KEY, ShooterConfig.DEFAULT_SCORE_RPM_OFFSET, -100.0, 100.0),
      new Number(ShooterConfig.FEED_RPM_TRIM_KEY, 1.0, 0.7, 1.6),
      new Number(ShooterConfig.tunedDistanceKey(0), 0.0, 0.0, 6.0),
      new Number(ShooterConfig.tunedRpmKey(0), 0.0, 0.0, 3000.0),
      new Number(ShooterConfig.tunedDistanceKey(1), 0.0, 0.0, 6.0),
      new Number(ShooterConfig.tunedRpmKey(1), 0.0, 0.0, 3000.0),
      new Number(ShooterConfig.tunedDistanceKey(2), 0.0, 0.0, 6.0),
      new Number(ShooterConfig.tunedRpmKey(2), 0.0, 0.0, 3000.0),
      new Number(ShooterConfig.tunedDistanceKey(3), 0.0, 0.0, 6.0),
      new Number(ShooterConfig.tunedRpmKey(3), 0.0, 0.0, 3000.0),
      new Number(NumbersTunables.AIM_KP, NumbersTunables.AIM_KP_DEFAULT, 0.0, 15.0),
      new Number(NumbersTunables.AIM_MAX_RATE, NumbersTunables.AIM_MAX_RATE_DEFAULT, 0.5, 10.0),
      new Number(NumbersTunables.AIM_EXIT_BEHIND, 0.286, 0.0, 0.5),
      new Number(frc.robot.intake.Intake.COLLECTION_VOLTS_KEY,
          frc.robot.intake.Intake.DEFAULT_COLLECTION_VOLTS,
          frc.robot.intake.Intake.MIN_COLLECTION_VOLTS, frc.robot.intake.Intake.MAX_COLLECTION_VOLTS),
      new Number(frc.robot.conveyor.Conveyor.SHOOT_VOLTS_KEY,
          frc.robot.conveyor.Conveyor.DEFAULT_SHOOT_VOLTS,
          frc.robot.conveyor.Conveyor.MIN_SHOOT_VOLTS, frc.robot.conveyor.Conveyor.MAX_SHOOT_VOLTS),
      new Number(frc.robot.feeder.Feeder.SHOOT_VOLTS_KEY,
          frc.robot.feeder.Feeder.DEFAULT_SHOOT_VOLTS,
          frc.robot.feeder.Feeder.MIN_SHOOT_VOLTS, frc.robot.feeder.Feeder.MAX_SHOOT_VOLTS),
      new Number(ShooterGainTuning.KP_KEY, ShooterConfig.KP, 0.0, 14.0),
      new Number(ShooterGainTuning.KS_KEY, ShooterConfig.KS, 0.0, 40.0),
      new Number(ShooterGainTuning.KV_KEY, ShooterConfig.KV, 0.0, 1.0),
      new Number(NumbersTunables.SWEEP_SECONDS, HopperManager.DEFAULT_SCORE_SWEEP_SECONDS, 0.0, 3.0),
      new Number(NumbersTunables.SWEEP_INCHES, 7.0, 7.0, 11.8),
      new Number(NumbersTunables.FUEL_ABOARD, 0.55, 0.0, 0.8));

  private final NetworkTableInstance nt;
  private final Path file;
  private Map<String, Double> saved;
  private Map<String, Double> observed;
  private double changedAt;
  private double lastAttempt = Double.NEGATIVE_INFINITY;
  private String error = "";
  private boolean pending;
  private boolean migrationPending;
  private boolean hasSavedFile;

  static NumbersTuning forRobot() {
    String override = System.getProperty("numbers.tuning.file");
    // HAL tests never share a disk file implicitly. An explicit path also permits desktop reload tests.
    Path file = override != null ? Path.of(override)
        : RobotBase.isSimulation() ? null
        : Path.of(System.getProperty("user.dir"), "numbers-tuning.properties");
    return new NumbersTuning(NetworkTableInstance.getDefault(), file);
  }

  NumbersTuning(NetworkTableInstance nt, Path file) {
    this.nt = nt;
    this.file = file;
    // Never replay a previous practice target into a new robot program or persist it to disk.
    nt.getEntry(ShooterConfig.MANUAL_SCORE_RPM_KEY).setDouble(0.0);
    nt.getEntry(ShooterConfig.MANUAL_SCORE_RPM_KEY).clearPersistent();
    Properties loaded = new Properties();
    if (file != null && Files.exists(file)) {
      try (var input = Files.newInputStream(file)) {
        loaded.load(input);
        if (!List.of("1", "2", "3").contains(loaded.getProperty(REVISION, "")))
          throw new IOException("unsupported tuning revision");
        hasSavedFile = true;
      } catch (IOException | RuntimeException e) {
        loaded.clear();
        error = "Load failed: " + e.getMessage();
      }
    }
    boolean oldCollectionRevision = List.of("1", "2").contains(loaded.getProperty(REVISION, ""));
    boolean migrated = oldCollectionRevision;
    for (Number setting : SETTINGS) {
      double value = setting.fallback();
      String text = loaded.getProperty(setting.key());
      if (text != null) {
        try {
          double raw = Double.parseDouble(text);
          if (!Double.isFinite(raw)) throw new IllegalArgumentException("non-finite value");
          value = setting.safe(raw);
          // Revision 3 stores actual volts. Clamp against the OLD bounds before reducing once,
          // so saved 10 V becomes 9 V rather than being prematurely clamped and scaled twice.
          if (oldCollectionRevision && setting.key().equals(frc.robot.intake.Intake.COLLECTION_VOLTS_KEY)) {
            value = setting.safe(Math.clamp(raw, 4.0, 10.0) * .9);
          }
          // Upgrade the old default once, retaining custom durations and all shot calibration.
          // Revision 2 lets a later deliberate 1.8 s choice survive a reboot.
          if ("1".equals(loaded.getProperty(REVISION))
              && setting.key().equals(NumbersTunables.SWEEP_SECONDS) && raw == 1.8) {
            // Preserve the historical revision-1 migration; new defaults do not rewrite saved tuning.
            value = 1.2;
            migrated = true;
          }
        } catch (RuntimeException e) {
          error = "Invalid saved value: " + setting.key();
        }
      }
      // File load is synchronous and wins over NT defaults before mechanisms are constructed.
      nt.getEntry(setting.key()).setDouble(value);
    }
    saved = read();
    observed = saved;
    migrationPending = migrated;
    pending = migrationPending;
  }

  private Map<String, Double> read() {
    Map<String, Double> values = new LinkedHashMap<>();
    for (Number setting : SETTINGS) {
      var entry = nt.getEntry(setting.key());
      double raw = entry.getDouble(setting.fallback());
      double safe = setting.safe(raw);
      if (Double.compare(raw, safe) != 0) entry.setDouble(safe);
      values.put(setting.key(), safe);
    }
    return values;
  }

  /** Disk writes occur only disabled, after half a second stable, at most once every two seconds. */
  void periodic(boolean disabled, double now) {
    Map<String, Double> current = read();
    if (!current.equals(observed)) {
      observed = current;
      changedAt = now;
    }
    pending = migrationPending || !current.equals(saved);
    if (!pending || !disabled || file == null || now - changedAt < 0.5 || now - lastAttempt < 2.0) return;
    lastAttempt = now;
    try {
      Properties values = new Properties();
      values.setProperty(REVISION, "3");
      current.forEach((key, value) -> values.setProperty(key, Double.toString(value)));
      Path parent = file.toAbsolutePath().getParent();
      Files.createDirectories(parent);
      Path next = file.resolveSibling(file.getFileName() + ".tmp");
      try (var output = new java.io.FileOutputStream(next.toFile())) {
        values.store(output, "Numbers shot/intake tuning; separate from physical calibration.");
        output.getFD().sync();
      }
      try {
        Files.move(next, file, StandardCopyOption.REPLACE_EXISTING, StandardCopyOption.ATOMIC_MOVE);
      } catch (AtomicMoveNotSupportedException e) {
        // Preserve the previous complete file; never silently switch to a non-atomic write.
        throw new IOException("atomic tuning save unsupported", e);
      }
      saved = current;
      migrationPending = false;
      pending = false;
      hasSavedFile = true;
      error = "";
    } catch (IOException | RuntimeException e) {
      error = "Save failed: " + e.getMessage();
    }
  }

  boolean pending() { return pending; }
  boolean hasSavedFile() { return hasSavedFile; }
  String error() { return error; }
  String path() { return file == null ? "simulation: memory only" : file.toAbsolutePath().toString(); }
}
