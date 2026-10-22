package frc.robot;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;

/** Proves issued commands through pose/aim loss; this does not assert physical speed tracking. */
class NumbersHeldHubDriveCapTest {
  private static void controls(double rt) {
    var pad=new org.wpilib.simulation.GamepadSim(Constants.Controllers.DRIVER);
    pad.setAxesMaximumIndex(5);pad.setAxesAvailable(0b111111);
    pad.setButtonsMaximumIndex(25);pad.setButtonsAvailable((1L<<26)-1);
    pad.setLeftX(-1);pad.setLeftY(0);pad.setRightX(.35);pad.setRightY(0);
    pad.setLeftTriggerAxis(0);pad.setRightTriggerAxis(rt);
    pad.notifyNewData();
  }
  @Test void heldRtKeepsActualManualAndShadowCommandsCappedWhenPoseLossStopsAim() throws Exception {
    assertTrue(HAL.initialize());
    org.wpilib.tunable.TunableRegistry.reset();
    org.wpilib.tunable.TunableRegistry.registerBackend("",
        new org.wpilib.backend.NetworkTablesTunableBackend(NetworkTableInstance.getDefault(),"/Tunables"));
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(true);controls(0);Thread.sleep(100);
    Numbers robot=new Numbers();
    try {
      robot.startTeleop();
      for(int i=0;i<10;i++){robot.periodic();Thread.sleep(20);}
      // Inject only the actual pose-usability fault at the existing aiming boundary.
      robot.aiming.setPoseUsable(()->false);
      controls(1);robot.updateShotHolds(true,false,false);
      boolean sawTranslation=false,sawManualYaw=false;
      for(boolean shadow:new boolean[]{false,true}) {
        NetworkTableInstance.getDefault().getTable("DSOptions").getEntry("AssistShadow").setBoolean(shadow);
        for(int i=0;i<25;i++) {
          robot.periodic();Thread.sleep(20);
          assertTrue(robot.robotManager.hubRequestHeld());
          assertFalse(robot.aiming.shotAim().active(),"fault removes aim without dropping held intent");
          var sent=robot.lastTeleopRequest();assertNotNull(sent);
          double speed=Math.hypot(sent.fieldVxMps(),sent.fieldVyMps());
          assertTrue(speed<=.75+1e-9,"actual issued translation stays capped, shadow="+shadow+" speed="+speed);
          sawTranslation|=speed>.1;sawManualYaw|=Math.abs(sent.omegaRadps())>.1;
        }
      }
      assertTrue(sawTranslation,"pose loss retains manual translation");
      assertTrue(sawManualYaw,"the driver retains yaw override");
      NetworkTableInstance.getDefault().getTable("DSOptions").getEntry("AssistShadow").setBoolean(false);
      DriverStationSim.setJoystickAxis(Constants.Controllers.DRIVER,0,0);
      DriverStationSim.notifyNewData();
      for(int i=0;i<25;i++){robot.periodic();Thread.sleep(20);}
      var stopped=robot.lastTeleopRequest();
      assertTrue(Math.hypot(stopped.fieldVxMps(),stopped.fieldVyMps())<.1,
          "stick release stops translation while hub request and pose fault remain");
      assertTrue(robot.robotManager.hubRequestHeld());
      controls(1);
      for(int i=0;i<15;i++){robot.periodic();Thread.sleep(20);}
      var beforeRelease=robot.lastTeleopRequest();
      for(int i=0;i<20 && (beforeRelease==null
          || Math.hypot(beforeRelease.fieldVxMps(),beforeRelease.fieldVyMps())<.1);i++) {
        robot.periodic();Thread.sleep(20);beforeRelease=robot.lastTeleopRequest();
        if(beforeRelease!=null) assertTrue(Math.hypot(beforeRelease.fieldVxMps(),beforeRelease.fieldVyMps())<=.75+1e-9);
      }
      double speedBeforeRelease=Math.hypot(beforeRelease.fieldVxMps(),beforeRelease.fieldVyMps());
      assertTrue(speedBeforeRelease>.1,"fixture observes a moving capped request before release");
      NetworkTableInstance.getDefault().getEntry(NumbersTunables.ACCEL_LIMIT).setDouble(1);
      double releaseTime=org.wpilib.system.Timer.getTimestamp();
      controls(0);robot.updateShotHolds(false,false,false);
      assertFalse(robot.robotManager.hubRequestHeld());
      assertEquals(Double.POSITIVE_INFINITY,robot.aiming.shotAim().capMps());
      robot.periodic();Thread.sleep(20);
      var afterRelease=robot.lastTeleopRequest();
      for(int i=0;i<20 && afterRelease.timestampSeconds()<=releaseTime;i++) {
        robot.periodic();Thread.sleep(5);afterRelease=robot.lastTeleopRequest();
      }
      assertTrue(afterRelease.timestampSeconds()>releaseTime,"observe the actual new release request");
      double speedAfterRelease=Math.hypot(afterRelease.fieldVxMps(),afterRelease.fieldVyMps());
      System.out.printf("[held-cap release] before=%s after=%s speedBefore=%.9f speedAfter=%.9f%n",
          beforeRelease,afterRelease,speedBeforeRelease,speedAfterRelease);
      assertTrue(speedAfterRelease<=speedBeforeRelease+.1000001,
          "normal release resumes from the capped internal limiter, not hidden full-stick velocity");
      NetworkTableInstance.getDefault().getTable("DSOptions").getEntry("AssistShadow").setBoolean(true);
      var pad=new org.wpilib.simulation.GamepadSim(Constants.Controllers.DRIVER);
      pad.setFaceUpButton(true);pad.notifyNewData();
      double shadowTime=org.wpilib.system.Timer.getTimestamp();
      robot.updateShotHolds(false,true,false);
      assertFalse(robot.robotManager.hubRequestHeld(),"Y arbitration clears the hub request");
      for(int i=0;i<5;i++){robot.periodic();Thread.sleep(20);}
      var shadowY=robot.lastTeleopRequest();
      for(int i=0;i<20 && shadowY.timestampSeconds()<=shadowTime;i++) {
        robot.periodic();Thread.sleep(5);shadowY=robot.lastTeleopRequest();
      }
      System.out.printf("[held-cap shadow] enabled=%s teleop=%s option=%s hubHeld=%s aim=%s cap=%s request=%s asked=%s%n",
          frc.lib.catalyst.util.RobotState.isEnabled(),frc.lib.catalyst.util.RobotState.isTeleop(),
          frc.robot.config.DSOptions.ASSIST_SHADOW.get(),robot.robotManager.hubRequestHeld(),
          robot.aiming.shotAim().active(),robot.aiming.shotAim().capMps(),shadowY,
          NetworkTableInstance.getDefault().getEntry("/Catalyst/Numbers/Shared/AskedSpeedMps").getDouble(Double.NaN));
      assertTrue(frc.robot.config.DSOptions.ASSIST_SHADOW.get(),"fixture entered raw shadow mode");
      assertTrue(shadowY.timestampSeconds()>shadowTime,"observe the actual new Y shadow request");
      assertFalse(robot.robotManager.hubRequestHeld());
      assertTrue(Math.hypot(shadowY.fieldVxMps(),shadowY.fieldVyMps())>1,
          "Y with no hub request retains the established raw shadow translation: "+shadowY);
      robot.updateShotHolds(true,false,true);
      assertFalse(robot.robotManager.hubRequestHeld(),"force arbitration clears the hub request");
      robot.updateShotHolds(true,false,false);robot.setDefend(true);
      assertFalse(robot.robotManager.hubRequestHeld(),"defend precedence clears the hub request");
      assertEquals(Double.POSITIVE_INFINITY,robot.aiming.shotAim().capMps());
    } finally {
      robot.endTeleop();org.wpilib.command3.Scheduler.getDefault().cancelAll();
      robot.drive.disableInternalSim();robot.drivetrain.close();
      DriverStationSim.setEnabled(false);DriverStationSim.notifyNewData();
      org.wpilib.tunable.TunableRegistry.reset();HAL.shutdown();
    }
  }
}
