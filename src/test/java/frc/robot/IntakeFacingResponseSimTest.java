package frc.robot;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.system.Timer;

/** Actual Phoenix native pose response; this cannot establish loaded traction on the real robot. */
class IntakeFacingResponseSimTest {
  private static void sticks(double leftX, double rightX) {
    int port=Constants.Controllers.DRIVER;
    DriverStationSim.setJoystickAxesMaximumIndex(port,3);
    DriverStationSim.setJoystickAxesAvailable(port,0b1111);
    DriverStationSim.setJoystickAxis(port,0,leftX);
    DriverStationSim.setJoystickAxis(port,1,0);
    DriverStationSim.setJoystickAxis(port,2,rightX);
    DriverStationSim.setJoystickAxis(port,3,0);
    DriverStationSim.notifyNewData();
  }
  private static void run(Numbers robot,int frames) throws Exception {
    for(int i=0;i<frames;i++){ robot.periodic(); Thread.sleep(20); }
  }
  private static String owner() {
    return NetworkTableInstance.getDefault().getEntry("/Catalyst/Numbers/Shared/HeadingOwner").getString("");
  }
  private static double error(Numbers robot,double target) {
    return Math.abs(Math.IEEEremainder(robot.drive.getPose().getRotation().getDegrees()-target,360));
  }
  private static double trial(Numbers robot,boolean red,double stick,double kP,double maxRate) throws Exception {
    sticks(0,0); robot.holdIntakeFacing(false); run(robot,25);
    robot.drive.resetPose(new Pose2d(8,2,Rotation2d.fromDegrees(red?180:0)));
    robot.resetSharedControl(); run(robot,15);
    var nt=NetworkTableInstance.getDefault();
    nt.getEntry(NumbersTunables.FACE_TRAVEL_KP).setDouble(kP);
    nt.getEntry(NumbersTunables.FACE_TRAVEL_MAX_RATE).setDouble(maxRate);
    double target=red?-90:90;
    robot.holdIntakeFacing(true); sticks(-stick,0);
    double began=Timer.getTimestamp(), reached=Double.NaN, signed=0;
    double last=robot.drive.getPose().getRotation().getDegrees(), overshoot=0;
    var tracePath=java.nio.file.Path.of("build","intake-facing",
        String.format("%s-stick%.2f-kp%.1f.csv",red?"red":"blue",stick,kP));
    java.nio.file.Files.createDirectories(tracePath.getParent());
    try(var trace=java.nio.file.Files.newBufferedWriter(tracePath)) {
    trace.write("seconds,headingDeg,requestedOmegaRadps,gyroOmegaRadps,errorDeg\n");
    for(int i=0;i<110;i++) {
      run(robot,1);
      double heading=robot.drive.getPose().getRotation().getDegrees();
      signed+=Math.IEEEremainder(heading-last,360); last=heading;
      overshoot=Math.max(overshoot,signed-90);
      trace.write(String.format(java.util.Locale.ROOT,"%.6f,%.6f,%.6f,%.6f,%.6f%n",
          Timer.getTimestamp()-began,heading,
          nt.getEntry("/Catalyst/Numbers/Shared/FaceRequestedRateRadps").getDouble(Double.NaN),
          robot.drive.getYawRateRadPerSec(),error(robot,target)));
      if(!Double.isFinite(reached)&&error(robot,target)<=5) reached=Timer.getTimestamp()-began;
      if(Double.isFinite(reached)&&Timer.getTimestamp()-began>=reached+.4) break;
    }
    }
    System.out.printf("[FACE response] red=%s stick=%.2f kp=%.1f cap=%.1f reached5deg=%.3fs overshoot=%.2fdeg%n",
        red,stick,kP,maxRate,reached,overshoot);
    assertTrue(Double.isFinite(reached),"facing reached90degrees; red="+red+" kP="+kP);
    assertTrue(signed>70,"real pose turned in the correct signed direction");
    assertEquals(0,error(robot,target),5,"final native heading settles");
    if(kP==Constants.Driving.FACE_TRAVEL_KP)
      assertTrue(overshoot<=10,"bounded NEW native overshoot: "+overshoot);
    assertEquals("FACE",owner());
    double rate=nt.getEntry("/Catalyst/Numbers/Shared/FaceRequestedRateRadps").getDouble(Double.NaN);
    assertTrue(Double.isFinite(rate)&&Math.abs(rate)<=maxRate+1e-9);
    return reached;
  }

  @Test void strongerTrackingIsFasterOnBothAlliancesAndManualSteeringStillWins() throws Exception {
    assertTrue(HAL.initialize());
    DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    sticks(0,0); Thread.sleep(100);
    Numbers robot=new Numbers();
    try {
      run(robot,10); robot.startTeleop(); run(robot,5);
      for(boolean red:new boolean[]{false,true}) {
        sticks(0,0); robot.holdIntakeFacing(false);
        DriverStationSim.setAllianceStationId(red?AllianceStationID.RED_1:AllianceStationID.BLUE_1);
        DriverStationSim.notifyNewData(); run(robot,20);
        assertEquals(red,Numbers.red());
        double oldGain=trial(robot,red,.40,5,4);
        double newGain=trial(robot,red,.40,Constants.Driving.FACE_TRAVEL_KP,
            Constants.Driving.FACE_TRAVEL_MAX_RATE_RADPS);
        assertTrue(newGain<oldGain*.90,"native moderate-speed response improves: old="+oldGain+" new="+newGain);
        trial(robot,red,1,Constants.Driving.FACE_TRAVEL_KP,Constants.Driving.FACE_TRAVEL_MAX_RATE_RADPS);
        sticks(-.4,1); run(robot,2);
        assertEquals("DRIVER",owner(),"manual yaw takes heading while LB stays held");
        double last=robot.drive.getPose().getRotation().getDegrees(), signed=0;
        for(int i=0;i<8;i++){run(robot,1);double heading=robot.drive.getPose().getRotation().getDegrees();
          signed+=Math.IEEEremainder(heading-last,360);last=heading;}
        assertTrue(signed < -5,"right stick physically turns clockwise instead of fighting LB");
        sticks(-.4,0); run(robot,2);
        assertEquals("FACE",owner(),"explicit facing resumes within2loops, without waiting0.3s or zero yaw");
        run(robot,60);
        assertEquals(0,error(robot,red?-90:90),5,"reacquisition settles on the intended intake heading");
        robot.holdIntakeFacing(false); sticks(0,0); run(robot,2);
        assertNotEquals("FACE",owner(),"release ends facing");
        assertEquals(.25,NetworkTableInstance.getDefault().getEntry("/Catalyst/Numbers/Shared/HeadingRampSeconds").getDouble(-1),1e-9);
      }
    } finally {
      robot.holdIntakeFacing(false); sticks(0,0); robot.endTeleop();
      Scheduler.getDefault().cancelAll();
      DriverStationSim.setEnabled(false); DriverStationSim.notifyNewData(); HAL.shutdown();
    }
  }
}
