package frc.robot;

import static org.junit.jupiter.api.Assertions.*;
import frc.robot.shooter.ShooterConfig;
import frc.robot.shooter.ShooterGainTuning;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Properties;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.networktables.NetworkTableInstance;

class NumbersTuningTest {
  @TempDir Path directory;

  @Test void changingTheDurationBackBeforeMigrationSavesStillUpgradesTheSchema() throws Exception {
    Path file = directory.resolve("edited-migration.properties");
    Files.writeString(file, "TUNING_REVISION=1\n" + NumbersTunables.SWEEP_SECONDS + "=1.8\n");
    try (var nt = NetworkTableInstance.create()) {
      NumbersTuning tuning = new NumbersTuning(nt, file);
      nt.getEntry(NumbersTunables.SWEEP_SECONDS).setDouble(1.8);
      tuning.periodic(false, 0);
      assertTrue(tuning.pending());
      tuning.periodic(true, .6);
      assertFalse(tuning.pending());
    }
    try (var nt = NetworkTableInstance.create()) {
      new NumbersTuning(nt, file);
      assertEquals(1.8, nt.getEntry(NumbersTunables.SWEEP_SECONDS).getDouble(0),
          "the operator's pre-save edit must not migrate again at reboot");
    }
  }

  @Test void oldDefaultSweepMigratesOnceWithoutChangingShotTuneOrWritingEnabled() throws Exception {
    Path file = directory.resolve("old-sweep.properties");
    String old = "TUNING_REVISION=1\n" + NumbersTunables.SWEEP_SECONDS + "=1.8\n"
        + ShooterConfig.RPM_TRIM_KEY + "=1.07\n" + ShooterConfig.HOOD_OFFSET_KEY + "=0.4\n";
    Files.writeString(file, old);
    try (var nt = NetworkTableInstance.create()) {
      NumbersTuning tuning = new NumbersTuning(nt, file);
      assertEquals(1.2, nt.getEntry(NumbersTunables.SWEEP_SECONDS).getDouble(0));
      assertEquals(1.07, nt.getEntry(ShooterConfig.RPM_TRIM_KEY).getDouble(0));
      assertEquals(.4, nt.getEntry(ShooterConfig.HOOD_OFFSET_KEY).getDouble(0));
      assertTrue(tuning.pending());
      tuning.periodic(false, 1);
      assertEquals(old, Files.readString(file), "enabled migration never writes the file");
      tuning.periodic(true, 1.1);
      assertFalse(tuning.pending());
      Properties disk = new Properties();
      try (var input = Files.newInputStream(file)) { disk.load(input); }
      assertEquals("2", disk.getProperty("TUNING_REVISION"));
      assertEquals("1.2", disk.getProperty(NumbersTunables.SWEEP_SECONDS));
      nt.getEntry(NumbersTunables.SWEEP_SECONDS).setDouble(1.8);
      tuning.periodic(true, 3);
      tuning.periodic(true, 3.6);
    }
    try (var nt = NetworkTableInstance.create()) {
      new NumbersTuning(nt, file);
      assertEquals(1.8, nt.getEntry(NumbersTunables.SWEEP_SECONDS).getDouble(0),
          "a deliberate revision-2 duration is preserved");
      assertEquals(1.07, nt.getEntry(ShooterConfig.RPM_TRIM_KEY).getDouble(0));
    }
  }

  @Test void oldSavedTuneKeepsItsCalibrationAndNewScoringTrimSavesAndReloads() throws Exception {
    Path file = directory.resolve("old-tuning.properties");
    Files.writeString(file, "TUNING_REVISION=1\n" + ShooterConfig.RPM_TRIM_KEY + "=1.07\n"
        + ShooterConfig.FEED_RPM_TRIM_KEY + "=1.2\n");
    try (var nt = NetworkTableInstance.create()) {
      NumbersTuning tuning = new NumbersTuning(nt, file);
      assertEquals(1.07, nt.getEntry(ShooterConfig.RPM_TRIM_KEY).getDouble(0));
      assertEquals(1.2, nt.getEntry(ShooterConfig.FEED_RPM_TRIM_KEY).getDouble(0));
      assertEquals(ShooterConfig.DEFAULT_SCORE_RPM_TRIM,
          nt.getEntry(ShooterConfig.SCORE_RPM_TRIM_KEY).getDouble(0));
      nt.getEntry(ShooterConfig.SCORE_RPM_TRIM_KEY).setDouble(1.0);
      tuning.periodic(true, 0);
      tuning.periodic(true, .6);
      assertFalse(tuning.pending());
    }
    try (var nt = NetworkTableInstance.create()) {
      new NumbersTuning(nt, file);
      assertEquals(1.0, nt.getEntry(ShooterConfig.SCORE_RPM_TRIM_KEY).getDouble(0));
      assertEquals(1.07, nt.getEntry(ShooterConfig.RPM_TRIM_KEY).getDouble(0));
      assertEquals(1.2, nt.getEntry(ShooterConfig.FEED_RPM_TRIM_KEY).getDouble(0));
    }
  }

  @Test void arbitraryMeasuredShotAndAimSettingsSurviveDisabledSaveAndReload() throws Exception {
    Path file = directory.resolve("points.properties");
    try (var nt = NetworkTableInstance.create()) {
      NumbersTuning tuning = new NumbersTuning(nt, file);
      nt.getEntry(ShooterConfig.tunedDistanceKey(0)).setDouble(1.9558);
      nt.getEntry(ShooterConfig.tunedRpmKey(0)).setDouble(1450);
      nt.getEntry(ShooterConfig.tunedDistanceKey(1)).setDouble(3.0);
      nt.getEntry(ShooterConfig.tunedRpmKey(1)).setDouble(1600);
      nt.getEntry(NumbersTunables.AIM_KP).setDouble(8.5);
      nt.getEntry(NumbersTunables.AIM_MAX_RATE).setDouble(4.0);
      tuning.periodic(false, 0);
      assertFalse(Files.exists(file));
      tuning.periodic(true, .6);
      assertTrue(tuning.hasSavedFile());
      assertFalse(tuning.pending());
    }
    try (var nt = NetworkTableInstance.create()) {
      new NumbersTuning(nt, file);
      assertEquals(1.9558, nt.getEntry(ShooterConfig.tunedDistanceKey(0)).getDouble(0));
      assertEquals(1450, nt.getEntry(ShooterConfig.tunedRpmKey(0)).getDouble(0));
      assertEquals(3.0, nt.getEntry(ShooterConfig.tunedDistanceKey(1)).getDouble(0));
      assertEquals(1600, nt.getEntry(ShooterConfig.tunedRpmKey(1)).getDouble(0));
      assertEquals(8.5, nt.getEntry(NumbersTunables.AIM_KP).getDouble(0));
      assertEquals(4.0, nt.getEntry(NumbersTunables.AIM_MAX_RATE).getDouble(0));
      assertEquals(0, nt.getEntry(ShooterConfig.MANUAL_SCORE_RPM_KEY).getDouble(-1));
    }
  }

  @Test void disabledSaveAndRebootRestoreRealSettingsWithoutPersistingSetup() throws Exception {
    Path file = directory.resolve("tuning.properties");
    try (var nt = NetworkTableInstance.create()) {
      NumbersTuning tuning = new NumbersTuning(nt, file);
      nt.getEntry(ShooterConfig.RPM_TRIM_KEY).setDouble(1.17);
      nt.getEntry(ShooterConfig.HOOD_OFFSET_KEY).setDouble(2.5);
      nt.getEntry(ShooterGainTuning.KP_KEY).setDouble(2.0);
      nt.getEntry(NumbersTunables.SWEEP_SECONDS).setDouble(2.5);
      nt.getEntry(NumbersTunables.FUEL_ABOARD).setDouble(0.60);
      nt.getEntry(frc.robot.intake.Intake.COLLECTION_VOLTS_KEY).setDouble(8.5);
      nt.getEntry(ShooterConfig.NEAR_RPM_TRIM_KEY).setDouble(0.95);
      nt.getEntry(ShooterConfig.FAR_RPM_TRIM_KEY).setDouble(1.05);
      nt.getEntry(ShooterConfig.FEED_RPM_TRIM_KEY).setDouble(1.2);
      nt.getEntry(ShooterConfig.MANUAL_SCORE_RPM_KEY).setDouble(1400.0);
      nt.getEntry(NumbersTunables.MEASURE_TRAVEL).setBoolean(true);
      nt.getEntry(NumbersTunables.FIND_MOTOR_ID).setDouble(31.0);
      tuning.periodic(false, 0.0);
      tuning.periodic(false, 10.0);
      assertFalse(Files.exists(file), "enabled loops must never write the file");
      assertTrue(tuning.pending());
      tuning.periodic(true, 10.1);
      assertTrue(tuning.hasSavedFile());
      assertFalse(tuning.pending());
      Properties disk = new Properties();
      try (var input = Files.newInputStream(file)) { disk.load(input); }
      assertFalse(disk.containsKey(NumbersTunables.MEASURE_TRAVEL));
      assertFalse(disk.containsKey(NumbersTunables.FIND_MOTOR_ID));
      assertFalse(disk.containsKey(ShooterConfig.MANUAL_SCORE_RPM_KEY));
      assertEquals(NumbersTuning.SETTINGS.size() + 1, disk.size(), "numeric allowlist and a schema revision only");
    }
    try (var restarted = NetworkTableInstance.create()) {
      restarted.getEntry(ShooterConfig.RPM_TRIM_KEY).setDouble(0.9);
      restarted.getEntry(ShooterConfig.MANUAL_SCORE_RPM_KEY).setDouble(2200.0);
      restarted.getEntry(ShooterConfig.MANUAL_SCORE_RPM_KEY).setPersistent();
      new NumbersTuning(restarted, file);
      assertEquals(0.0, restarted.getEntry(ShooterConfig.MANUAL_SCORE_RPM_KEY).getDouble(-1));
      assertFalse(restarted.getEntry(ShooterConfig.MANUAL_SCORE_RPM_KEY).isPersistent());
      assertEquals(1.17, restarted.getEntry(ShooterConfig.RPM_TRIM_KEY).getDouble(0), 1e-9);
      assertEquals(2.5, restarted.getEntry(ShooterConfig.HOOD_OFFSET_KEY).getDouble(0), 1e-9);
      assertEquals(2.0, restarted.getEntry(ShooterGainTuning.KP_KEY).getDouble(0), 1e-9);
      assertEquals(2.5, restarted.getEntry(NumbersTunables.SWEEP_SECONDS).getDouble(0), 1e-9);
      assertEquals(0.60, restarted.getEntry(NumbersTunables.FUEL_ABOARD).getDouble(0), 1e-9);
      assertEquals(8.5, restarted.getEntry(frc.robot.intake.Intake.COLLECTION_VOLTS_KEY).getDouble(0), 1e-9);
      assertEquals(0.95, restarted.getEntry(ShooterConfig.NEAR_RPM_TRIM_KEY).getDouble(0), 1e-9);
      assertEquals(1.05, restarted.getEntry(ShooterConfig.FAR_RPM_TRIM_KEY).getDouble(0), 1e-9);
      assertEquals(1.2, restarted.getEntry(ShooterConfig.FEED_RPM_TRIM_KEY).getDouble(0), 1e-9);
      assertFalse(restarted.getEntry(NumbersTunables.MEASURE_TRAVEL).getBoolean(false));
    }
  }

  @Test void malformedAndUnknownRevisionCannotPreventStartupOrReplayUnboundedValues() throws Exception {
    Path file = directory.resolve("tuning.properties");
    Files.writeString(file, "TUNING_REVISION=1\nbroken=" + "\\" + "uZZZZ\n");
    try (var nt = NetworkTableInstance.create()) {
      NumbersTuning tuning = new NumbersTuning(nt, file);
      assertFalse(tuning.error().isEmpty());
      assertEquals(1.0, nt.getEntry(ShooterConfig.RPM_TRIM_KEY).getDouble(0));
    }
    Files.writeString(file, "TUNING_REVISION=99\n" + ShooterConfig.RPM_TRIM_KEY + "=1.2\n");
    try (var nt = NetworkTableInstance.create()) {
      NumbersTuning tuning = new NumbersTuning(nt, file);
      assertTrue(tuning.error().contains("revision"));
      assertEquals(1.0, nt.getEntry(ShooterConfig.RPM_TRIM_KEY).getDouble(0));
    }
  }

  @Test void savedAndLiveNaNInfinityAndOutOfRangeAreBounded() throws Exception {
    Path file = directory.resolve("tuning.properties");
    Files.writeString(file, "TUNING_REVISION=1\n" + ShooterConfig.RPM_TRIM_KEY + "=50\n"
        + ShooterGainTuning.KP_KEY + "=NaN\n" + NumbersTunables.SWEEP_INCHES + "=5\n");
    try (var nt = NetworkTableInstance.create()) {
      NumbersTuning tuning = new NumbersTuning(nt, file);
      assertEquals(1.4, nt.getEntry(ShooterConfig.RPM_TRIM_KEY).getDouble(0));
      assertEquals(ShooterConfig.KP, nt.getEntry(ShooterGainTuning.KP_KEY).getDouble(0));
      assertEquals(7.0, nt.getEntry(NumbersTunables.SWEEP_INCHES).getDouble(0));
      nt.getEntry(ShooterConfig.HOOD_OFFSET_KEY).setDouble(Double.POSITIVE_INFINITY);
      nt.getEntry(ShooterGainTuning.KS_KEY).setDouble(-50);
      tuning.periodic(false, 0.0);
      assertEquals(0.0, nt.getEntry(ShooterConfig.HOOD_OFFSET_KEY).getDouble(99));
      assertEquals(0.0, nt.getEntry(ShooterGainTuning.KS_KEY).getDouble(99));
    }
  }

  @Test void failedSavePreservesPriorCompleteFileAndRetriesAtBoundedRate() throws Exception {
    Path file = directory.resolve("tuning.properties");
    try (var nt = NetworkTableInstance.create()) {
      NumbersTuning tuning = new NumbersTuning(nt, file);
      nt.getEntry(ShooterConfig.RPM_TRIM_KEY).setDouble(1.1);
      tuning.periodic(true, 0.0);
      tuning.periodic(true, 0.6);
      String prior = Files.readString(file);
      Path blocked = file.resolveSibling("tuning.properties.tmp");
      Files.createDirectory(blocked);
      nt.getEntry(ShooterConfig.RPM_TRIM_KEY).setDouble(1.2);
      tuning.periodic(true, 3.0);
      tuning.periodic(true, 3.6);
      assertTrue(tuning.pending());
      assertTrue(tuning.error().contains("Save failed"));
      assertEquals(prior, Files.readString(file));
      Files.delete(blocked);
      tuning.periodic(true, 4.0);
      assertEquals(prior, Files.readString(file), "a control-loop retry must not hit disk every tick");
      tuning.periodic(true, 5.7);
      assertFalse(tuning.pending());
      assertEquals("", tuning.error());
      assertNotEquals(prior, Files.readString(file));
    }
  }
}
