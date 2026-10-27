package frc.robot;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;

/** Actual Numbers composition with NT camera inputs; this does not qualify physical cameras. */
class NumbersThreeCameraFusionTest {
  @Test void allThreeMultiTagSourcesReachNativeAndFrameworkControlPose() throws Exception {
    assertTrue(HAL.initialize());
    DriverStationSim.setDsAttached(false);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    Thread.sleep(100);
    var robot = new Numbers();
    try {
    robot.drive.resetPose(new Pose2d(3,3,Rotation2d.ZERO));
    for(int i=0;i<20;i++) {robot.periodic();Thread.sleep(20);}
    var nt=NetworkTableInstance.getDefault();
    assertFalse(robot.vision.isSeeded(), "without tags startup must not invent a field position");
    assertTrue(nt.getEntry("/Catalyst/Numbers/Vision/AcquiringInitialPose").getBoolean(false));
    // A single test-only shot consumer reads the actual shared fused pose; no camera owns an aim.
    var shotConsumer=new frc.robot.aiming.ShotAim(new frc.robot.aiming.AimDriveShaper(
        new frc.robot.aiming.AimDriveShaper.Config(),
        new double[][]{{.2794,.2985},{.2794,-.2985},{-.2794,.2985},{-.2794,-.2985}}));
    shotConsumer.setExitBehindM(0);
    shotConsumer.setTimeOfFlight(d->.4);
    shotConsumer.start(frc.robot.aiming.ShotAim.Mode.SCORE,org.wpilib.system.Timer.getTimestamp());
    double minX=Double.POSITIVE_INFINITY,maxX=Double.NEGATIVE_INFINITY,maxYaw=0;
    double minReference=Double.POSITIVE_INFINITY,maxReference=Double.NEGATIVE_INFINITY;
    for(int frame=0;frame<30;frame++) {
      if (frame == 5) {
        assertTrue(robot.vision.isSeeded(), "startup periodic must seed before any DS attaches or enable");
        assertTrue(robot.drive.getPose().getX() > 3.4);
        DriverStationSim.setDsAttached(true);
        DriverStationSim.notifyNewData();
      }
      for(var camera:Constants.Vision.ALL) {
        var table=nt.getTable(camera.name());
        table.getEntry("tv").setDouble(1);
        table.getEntry("hb").setDouble(frame+1);
        table.getEntry("tid").setDouble(frame%2==0?20:21);
        // Solver confidence changes while one tag remains; primary ordering is independent.
        double tagCount=frame>=10 && frame<20 ? 1 : 2;
        double noise=frame%2==0?.005:-.005;
        double[] pose={3.5+frame*.0001+noise,3+noise,0,0,0,0,0,tagCount,.5,2,1};
        table.getEntry("botpose_wpiblue").setDoubleArray(pose);
        table.getEntry("botpose_orb_wpiblue").setDoubleArray(pose);
      }
      nt.flush();Thread.sleep(20);
      robot.periodic();
      assertFalse(org.wpilib.driverstation.RobotState.isEnabled());
      var fused=robot.cameraRig().nativePose();
      shotConsumer.updateMeasuredMotion(org.wpilib.system.Timer.getTimestamp(),fused.getX(),fused.getY(),
          fused.getRotation().getRadians(),0,0,0,0,0,2.5,3);
      if(frame>=5) {
        var current=robot.drive.getPose();
        minX=Math.min(minX,current.getX());maxX=Math.max(maxX,current.getX());
        maxYaw=Math.max(maxYaw,Math.abs(current.getRotation().getDegrees()));
        double reference=shotConsumer.tracker().referenceRad();
        assertTrue(Double.isFinite(reference));
        minReference=Math.min(minReference,reference);maxReference=Math.max(maxReference,reference);
      }
    }
    var rig=robot.cameraRig();
    assertEquals(3,rig.cameras().size());
    assertEquals(3,rig.health().reports().size());
    assertTrue(robot.vision.getTotalAccepted()>=60,
        "all three sources remain active through fusion: "+robot.vision.getTotalAccepted());
    assertTrue(rig.nativePose().getX()>3.4,"camera fixes reach the drivetrain estimator");
    assertTrue(rig.controlPose().getX()>3.3,"the same observations reach PhysicsCore's framework pose");
    assertEquals(robot.physics.motion().pose(),rig.controlPose());
    assertTrue(Double.isFinite(rig.acceptedFixAgeSeconds()));
    assertTrue(nt.getEntry("/Catalyst/Numbers/Vision/StartupSeeded").getBoolean(false));
    assertFalse(nt.getEntry("/Catalyst/Numbers/Vision/AcquiringInitialPose").getBoolean(true));
    assertTrue(maxX-minX<.03,"2->1->2 solver tags do not oscillate the stationary fused pose");
    assertTrue(maxYaw<1,"changing primary/tag count does not steer the gyro heading");
    System.out.printf("[three-camera] stationary position spread=%.9fm yaw max=%.9fdeg reference spread=%.9fdeg%n",
        maxX-minX,maxYaw,Math.toDegrees(maxReference-minReference));
    assertTrue(Math.toDegrees(maxReference-minReference)<.5,
        "shared fused pose keeps one shot reference bounded through 2->1->2 and small camera noise");
    int beforeDropout=robot.vision.getTotalAccepted();
    for(int frame=30;frame<42;frame++) {
      for(var camera:java.util.List.of(Constants.Vision.LEFT,Constants.Vision.RIGHT)) {
        var table=nt.getTable(camera.name());
        table.getEntry("hb").setDouble(frame+1);
        double[] pose={3.5+frame*.0001,3,0,0,0,0,0,2,.5,2,1};
        table.getEntry("botpose_wpiblue").setDoubleArray(pose);
        table.getEntry("botpose_orb_wpiblue").setDoubleArray(pose);
      }
      nt.flush();Thread.sleep(20);
      robot.periodic();
    }
    assertTrue(robot.vision.getTotalAccepted()>=beforeDropout+20,
        "side camera poses keep refreshing when the rear stops publishing");
    assertEquals(robot.physics.motion().pose(),robot.cameraRig().controlPose());
    } finally {
      robot.drive.disableInternalSim();
      robot.drivetrain.close();
      HAL.shutdown();
    }
  }
}
