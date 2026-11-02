package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;

/**
 * The actual WPILib motor plant used by Phoenix, driven by Numbers' configured velocity gains.
 *
 * <p>Checks the sampled drive loop independently of host scheduling, CAN status timing, steering,
 * and shot permission. Steering is already settled at each requested wheel direction. This is a
 * deterministic plant regression, not a replacement for NumbersShootingSimTest's native integration.
 * No drivetrain or motor controller is constructed, and no real hardware is commanded.
 */
class SwerveSimulationModelTest {
  private static final double SCORING_MPS = frc.robot.aiming.ShotAim.SCORE_SPEED_CAP_MPS;
  private static final double SPEED_TOLERANCE_MPS = 0.1;
  private static final double BATTERY_VOLTS = 12.0;

  @BeforeAll static void initializeHal() {
    assertTrue(HAL.initialize(), "TunerConstants' platform metadata needs HAL");
  }

  @AfterAll static void shutdownHal() {
    HAL.shutdown();
  }

  /** Same output-shaft model, rotor feedback convention and voltage friction as Phoenix's plant. */
  private static final class WheelPlant {
    private final SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration,
        CANcoderConfiguration> config;
    private final DCMotorSim plant;
    private double integral, previousError, previousReference;

    WheelPlant(SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration,
        CANcoderConfiguration> config) {
      this.config = config;
      DCMotor motor = DCMotor.getKrakenX60Foc(1);
      plant = new DCMotorSim(Models.singleJointedArmFromPhysicalConstants(
          motor, config.DriveInertia, config.DriveMotorGearRatio), motor);
    }

    double step(double targetWheelMps, double dt) {
      double rotorRps = plant.getAngularVelocity() * config.DriveMotorGearRatio / (2 * Math.PI);
      double reference = targetWheelMps * config.DriveMotorGearRatio / (2 * Math.PI * config.WheelRadius);
      double error = reference - rotorRps;
      integral += error * dt;
      Slot0Configs gains = config.DriveMotorGains;
      double volts = gains.kS * Math.signum(reference) + gains.kV * reference
          + gains.kA * (reference - previousReference) / dt
          + gains.kP * error + gains.kI * integral + gains.kD * (error - previousError) / dt;
      previousError = error;
      previousReference = reference;
      volts = Math.clamp(volts, -BATTERY_VOLTS, BATTERY_VOLTS);
      // Phoenix SimSwerveDrivetrain.addFriction uses voltage friction before advancing DCMotorSim.
      double input = Math.abs(volts) < config.DriveFrictionVoltage ? 0
          : volts - Math.copySign(config.DriveFrictionVoltage, volts);
      plant.setInput(0, input);
      plant.update(dt);
      return plant.getAngularVelocity() * config.WheelRadius;
    }
  }

  @Test void scoringTranslationTracksAndStopsAtFiveMillisecondAndJitteredCadence() {
    verifyMotion(false, 0);
    verifyMotion(true, 0);
  }

  @Test void simultaneousYawWheelDemandsPreserveScoringTranslationAndStopTranslationOnRelease() {
    // The manual-turn path still caps chassis translation, even when individual wheels move faster.
    verifyMotion(false, 1.5);
    verifyMotion(true, 1.5);
  }

  @Test void actualRobotRetainsTheOriginalNonSimulationInertia() {
    assertEquals(0.001, TunerConstants.driveInertiaKgM2(false), 0,
        "the desktop load correction must not change the real robot's marshalled configuration");
  }

  private static void verifyMotion(boolean jitter, double omega) {
    var modules = java.util.List.of(TunerConstants.FrontLeft, TunerConstants.FrontRight,
        TunerConstants.BackLeft, TunerConstants.BackRight);
    WheelPlant[] plants = modules.stream().map(WheelPlant::new).toArray(WheelPlant[]::new);
    SwerveDriveKinematics kinematics = new SwerveDriveKinematics(modules.stream()
        .map(c -> new Translation2d(c.LocationX, c.LocationY)).toArray(Translation2d[]::new));
    var targets = kinematics.toSwerveModuleVelocities(new ChassisVelocities(SCORING_MPS, 0, omega));
    var translationReleased = kinematics.toSwerveModuleVelocities(new ChassisVelocities(0, 0, omega));
    double largestTrackingError = 0;
    double releaseSpeed = Double.POSITIVE_INFINITY;
    int samples = 0;
    for (double t = 0; t < 3;) {
      double dt = jitter && samples % 17 == 16 ? 0.012 : 0.005;
      boolean released = t >= 2;
      var currentTargets = released ? translationReleased : targets;
      SwerveModuleVelocity[] measured = new SwerveModuleVelocity[plants.length];
      for (int i = 0; i < plants.length; i++) {
        double speed = plants[i].step(currentTargets[i].velocity, dt);
        assertTrue(Double.isFinite(speed), "the configured sampled wheel plant must remain finite");
        measured[i] = new SwerveModuleVelocity(speed, currentTargets[i].angle);
      }
      var actual = kinematics.toChassisVelocities(measured);
      double actualSpeed = Math.hypot(actual.vx, actual.vy);
      if (!released && t >= 0.4) {
        double error = Math.hypot(actual.vx - SCORING_MPS, actual.vy);
        largestTrackingError = Math.max(largestTrackingError, error);
        assertTrue(error <= SPEED_TOLERANCE_MPS,
            "sampled scoring translation error=" + error + ", t=" + t + ", dt=" + dt
                + ", yaw=" + omega + ", actual=" + actualSpeed);
      }
      // Same 0.1 m/s release requirement as the native shooting test, after its 30 x 20 ms window.
      if (released && t >= 2.6) {
        releaseSpeed = actualSpeed;
        assertTrue(actualSpeed < SPEED_TOLERANCE_MPS,
            "translation must stop on release: " + actualSpeed + ", dt=" + dt + ", yaw=" + omega);
        assertTrue(Math.abs(actual.omega - omega) < 0.1,
            "translation release must retain the requested manual yaw: " + actual.omega
                + ", requested=" + omega);
      }
      t += dt;
      samples++;
    }
    assertTrue(samples > 0 && Double.isFinite(releaseSpeed));
    System.out.printf("[swerve-model] jitter=%s yaw=%.1f maxTrackingError=%.6f releaseSpeed=%.6f%n",
        jitter, omega, largestTrackingError, releaseSpeed);
  }
}