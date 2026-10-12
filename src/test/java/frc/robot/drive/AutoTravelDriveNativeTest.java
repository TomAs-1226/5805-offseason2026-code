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
import org.wpilib.simulation.DriverStationSim;

/** Native request mode/frame checks; does not claim a simulated motor proves ramp traction. */
class AutoTravelDriveNativeTest {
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
