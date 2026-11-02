package frc.robot.drive;

import static org.junit.jupiter.api.Assertions.*;
import com.ctre.phoenix6.signals.ControlModeValue;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import frc.robot.TunerConstants;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.simulation.DriverStationSim;

/** Native request mode/frame checks; does not claim a simulated motor proves ramp traction. */
class AutoTravelDriveNativeTest {
  private static void assertFieldRequest(SwerveDrivetrain<?, ?, ?> drive, double vx, double vy,
      double omega, String context) throws InterruptedException {
    var kinematics = new SwerveDriveKinematics(drive.getModuleLocations());
    long end = System.nanoTime() + 500_000_000L;
    double fieldX = Double.NaN, fieldY = Double.NaN, turn = Double.NaN;
    do {
      var frame = drive.getStateCopy();
      var body = kinematics.toChassisVelocities(frame.ModuleTargets);
      fieldX = body.vx * frame.Pose.getRotation().getCos() - body.vy * frame.Pose.getRotation().getSin();
      fieldY = body.vx * frame.Pose.getRotation().getSin() + body.vy * frame.Pose.getRotation().getCos();
      turn = body.omega;
      if (Math.abs(fieldX - vx) <= .02 && Math.abs(fieldY - vy) <= .02 && Math.abs(turn - omega) <= .02) break;
      Thread.sleep(5);
    } while (System.nanoTime() < end);
    assertEquals(vx, fieldX, .02, context + " field X");
    assertEquals(vy, fieldY, .02, context + " field Y");
    assertEquals(omega, turn, .02, context + " signed rotation");
  }

  private static void awaitMode(SwerveDrivetrain<?, ?, ?> drive, boolean velocity) throws Exception {
    long end=System.nanoTime()+1_000_000_000L;
    boolean matches;
    do {
      Thread.sleep(20);
      matches=true;
      for (int i=0;i<4;i++) {
        var signal=drive.getModule(i).getDriveMotor().getControlMode();
        var mode=signal.getValue();
        matches &= signal.getStatus().isOK() && signal.getTimestamp().getLatency()<=.1
            && (velocity ? mode==ControlModeValue.VelocityVoltage || mode==ControlModeValue.VelocityVoltageFOC
                : mode==ControlModeValue.VoltageOut || mode==ControlModeValue.VoltageFOC);
      }
    } while(!matches && System.nanoTime()<end);
    assertTrue(matches,"all four actual native motors must accept the requested drive mode");
  }

  @Test void autoUsesVelocityInAbsoluteFieldFrameAndTeleopRetainsItsOwnMode() throws Exception {
    assertTrue(HAL.initialize());
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    Thread.sleep(100);
    var travel=new AutoTravelDrive();
    try(var drive=TunerConstants.createDrivetrain()) {
      drive.resetPose(new Pose2d(13,4,Rotation2d.ZERO));
      drive.setOperatorForwardDirection(Rotation2d.fromDegrees(180));
      for(int i=0;i<4;i++) {
        drive.getModule(i).getDriveMotor().getSimState().setSupplyVoltage(12);
        drive.getModule(i).getSteerMotor().getSimState().setSupplyVoltage(12);
        assertTrue(drive.getModule(i).getDriveMotor().getControlMode().setUpdateFrequency(100).isOK());
      }
      for(double sign:new double[]{-1,1}) {
        travel.apply(drive,sign*3.2,.10,0);
        awaitMode(drive,true);
        double vx=0,vy=0;
        for(var module:drive.getState().ModuleTargets) {
          vx+=module.velocity*module.angle.getCos()/4;
          vy+=module.velocity*module.angle.getSin()/4;
        }
        assertEquals(sign*3.2,vx,.02,"Red operator perspective must not rotate field-absolute auto travel");
        assertEquals(.10,vy,.02);
      }
      // Every distinct center/trench/shot heading used by the selectable autos. Wheel targets
      // must retain both field translation and rotation sign regardless of operator alliance.
      for (boolean red : new boolean[] {false, true}) {
        DriverStationSim.setAllianceStationId(red ? org.wpilib.hardware.hal.AllianceStationID.RED_1
            : org.wpilib.hardware.hal.AllianceStationID.BLUE_1);
        DriverStationSim.notifyNewData();
        drive.setOperatorForwardDirection(Rotation2d.fromDegrees(red ? 180 : 0));
        for (double heading : new double[] {-150, -90, -30, 0, 30, 90, 150, 180}) {
          drive.resetPose(new Pose2d(8, 4, Rotation2d.fromDegrees(heading)));
          long end = System.nanoTime() + 500_000_000L;
          while (Math.abs(drive.getStateCopy().Pose.getRotation()
              .minus(Rotation2d.fromDegrees(heading)).getRadians()) > 1e-6 && System.nanoTime() < end)
            Thread.sleep(5);
          assertEquals(0, drive.getStateCopy().Pose.getRotation()
              .minus(Rotation2d.fromDegrees(heading)).getRadians(), 1e-6, "native reset must publish first");
          for (double omega : new double[] {-.75, .75}) {
            travel.apply(drive, 1.7, -.35, omega);
            assertFieldRequest(drive, 1.7, -.35, omega, "red=" + red + " heading=" + heading);
          }
        }
      }
      travel.apply(drive,0,0,0);
      awaitMode(drive,true);
      for(var module:drive.getState().ModuleTargets) assertEquals(0,module.velocity,1e-9);
      DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
      DriverStationSim.notifyNewData();
      Thread.sleep(100);
      travel.apply(drive,1,0,0);
      awaitMode(drive,false);
    } finally {
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
    }
  }
}
