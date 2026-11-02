package frc.robot.aiming;

import static org.junit.jupiter.api.Assertions.*;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.signals.ControlModeValue;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import frc.robot.TunerConstants;
import frc.robot.drive.FieldAbsoluteDrive;
import java.util.concurrent.atomic.AtomicBoolean;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;

/** Native request checks, not a claim that inherited velocity gains are tuned on the robot. */
class AimedDriveNativeTest {
  private static void awaitControls(SwerveDrivetrain<TalonFX, TalonFX, CANcoder> drive,
      boolean velocity) throws InterruptedException {
    // Native swerve bypasses ParentDevice.setControlPrivate, so getAppliedControl() remains its
    // Java-only EmptyControl cache. Read the motor's real native status signal instead.
    Thread.sleep(30);
    long end = System.nanoTime() + 1_000_000_000L;
    boolean ready;
    do {
      ready = true;
      for (int i = 0; i < 4; i++) {
        var signal = drive.getModule(i).getDriveMotor().getControlMode();
        double age = signal.getTimestamp().getLatency();
        ready &= signal.getStatus().isOK() && Double.isFinite(age) && age >= 0 && age <= .1
            && matches(signal.getValue(), velocity);
      }
      if (ready) break;
      Thread.sleep(20);
    } while (System.nanoTime() < end);
    for (int i = 0; i < 4; i++) {
      var signal = drive.getModule(i).getDriveMotor().getControlMode();
      double age = signal.getTimestamp().getLatency();
      assertTrue(signal.getStatus().isOK(), "module " + i + " native mode status " + signal.getStatus());
      assertTrue(Double.isFinite(age) && age >= 0 && age <= .1, "module " + i + " stale native mode " + age);
      assertTrue(matches(signal.getValue(), velocity),
          "module " + i + " expected " + (velocity ? "velocity voltage" : "open voltage")
              + ", actual native mode " + signal.getValue());
    }
  }

  private static boolean matches(ControlModeValue mode, boolean velocity) {
    return velocity ? mode == ControlModeValue.VelocityVoltage || mode == ControlModeValue.VelocityVoltageFOC
        : mode == ControlModeValue.VoltageOut || mode == ControlModeValue.VoltageFOC;
  }

  private static void mode(RobotMode mode) throws InterruptedException {
    DriverStationSim.setRobotMode(mode);
    DriverStationSim.notifyNewData();
    Thread.sleep(100);
  }

  @Test void plainAndAimedTeleopUseVelocityVoltageWithLiveFallbackAndAbsoluteFieldFrame() throws Exception {
    assertTrue(HAL.initialize());
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    mode(RobotMode.TELEOPERATED);
    assertTrue(RobotState.isTeleop());
    var live = new AtomicBoolean(true);
    var enabledMode = (java.util.function.BooleanSupplier) () -> RobotState.isTeleop() && live.get();
    var plain = new FieldAbsoluteDrive(enabledMode);
    var aimed = new AimedDrive(enabledMode);
    try (var drivetrain = TunerConstants.createDrivetrain()) {
      drivetrain.resetPose(new Pose2d(13, 4, Rotation2d.ZERO));
      // Pretend the operator is on Red; these requests are already Blue-field velocities.
      drivetrain.setOperatorForwardDirection(Rotation2d.fromDegrees(180));
      for (int i = 0; i < 4; i++) {
        drivetrain.getModule(i).getDriveMotor().getSimState().setSupplyVoltage(12);
        drivetrain.getModule(i).getSteerMotor().getSimState().setSupplyVoltage(12);
        assertTrue(drivetrain.getModule(i).getDriveMotor().getControlMode().setUpdateFrequency(100).isOK());
      }
      plain.apply(drivetrain, 1, .2, 0);
      awaitControls(drivetrain, true);
      double vx = 0, vy = 0;
      for (var module : drivetrain.getState().ModuleTargets) {
        vx += module.velocity * module.angle.getCos() / 4;
        vy += module.velocity * module.angle.getSin() / 4;
      }
      assertEquals(1, vx, .02, "the Red operator perspective must not rotate an absolute field request");
      assertEquals(.2, vy, .02);

      var aim = new ShotAim(new AimDriveShaper(new AimDriveShaper.Config(),
          new double[][] {{.2794,.29845},{.2794,-.29845},{-.2794,.29845},{-.2794,-.29845}}));
      aim.setExitBehindM(0);
      aim.start(ShotAim.Mode.SCORE, 0);
      aim.update(0, 13, 4, 0, 0, .3, .1, 10, 4);
      var request = aimed.request(aim);
      assertNotNull(request);
      assertEquals(SwerveRequest.ForwardPerspectiveValue.BlueAlliance, request.ForwardPerspective);
      assertEquals(SwerveRequest.TargetDirectionPerspectiveValue.BlueAlliance, request.TargetDirectionPerspective);
      assertEquals(DriveRequestType.Velocity, request.DriveRequestType);
      assertTrue(aimed.apply(drivetrain, aim));
      awaitControls(drivetrain, true);

      live.set(false);
      plain.apply(drivetrain, 1, .2, 0);
      awaitControls(drivetrain, false);
      assertEquals(DriveRequestType.OpenLoopVoltage, aimed.request(aim).DriveRequestType);
      assertTrue(aimed.apply(drivetrain, aim));
      awaitControls(drivetrain, false);

      live.set(true);
      mode(RobotMode.AUTONOMOUS);
      assertFalse(RobotState.isTeleop());
      plain.apply(drivetrain, 1, .2, 0);
      awaitControls(drivetrain, false);
      assertEquals(DriveRequestType.OpenLoopVoltage, aimed.request(aim).DriveRequestType);
      assertTrue(aimed.apply(drivetrain, aim));
      awaitControls(drivetrain, false);

      mode(RobotMode.TELEOPERATED);
      plain.apply(drivetrain, 0, 0, 0); // The disabled/stale caller sends this same zero request.
      awaitControls(drivetrain, true);
      for (int i = 0; i < 4; i++) {
        var reference = drivetrain.getModule(i).getDriveMotor().getClosedLoopReference();
        assertTrue(reference.getStatus().isOK());
        assertEquals(0, reference.getValueAsDouble(), 1e-9);
        assertEquals(0, drivetrain.getState().ModuleTargets[i].velocity, 1e-9);
      }
      aim.stop();
      assertFalse(aimed.apply(drivetrain, aim), "inactive aiming must not overwrite the caller's zero request");
    } finally {
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
      HAL.shutdown();
    }
  }
}
