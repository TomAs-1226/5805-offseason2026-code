package frc.robot;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.*;
import frc.lib.catalyst.physics.*;
import frc.lib.catalyst.physics.model.RobotModel;
import frc.lib.catalyst.physics.observation.PoseObservation;

class NumbersVisionEvidenceTest {
  private static PhysicsCore core() {
    var c=PhysicsCore.builder().robotModel(RobotModel.builder().massKg(60)
        .footprintMeters(.7,.7).centerOfMassHeightMeters(.2).build())
        .withLogging(false).withAlerts(false).clock(()->.04).withMotionObserver(true)
        .withGyroWheelOdometryControl(true).withGyroWheelOdometry(new Translation2d(.3,.3),new Translation2d(.3,-.3),
            new Translation2d(-.3,.3),new Translation2d(-.3,-.3)).build();
    for(int i=0;i<3;i++) {
      var p=new SwerveModulePosition[4];
      for(int j=0;j<4;j++) p[j]=new SwerveModulePosition(i*.02,Rotation2d.ZERO);
      c.update(new PhysicsSample(i*.02,new Pose2d(i*.02,0,Rotation2d.ZERO),
          new ChassisVelocities(1,0,0),null,Translation2d.ZERO,0),Rotation2d.ZERO,p);
    }
    return c;
  }
  @Test void rejectedShadowFixCannotRefreshFreshTagCertificate() {
    var c=core();
    assertTrue(Double.isNaN(Numbers.acceptedShadowVisionAgreement(c,
        new PoseObservation(new Pose2d(2.04,0,Rotation2d.ZERO),.04,.1,"camera"),0)));
  }
  @Test void weightedCorrectionCannotErasePreCorrectionDisagreement() {
    var c=core();
    assertEquals(.4,Numbers.acceptedShadowVisionAgreement(c,
        new PoseObservation(new Pose2d(.44,0,Rotation2d.ZERO),.04,.1,"camera"),0),1e-9);
    assertEquals(.4,c.lastAcceptedShadowPoseFix().orElseThrow().innovationMeters(),1e-9);
  }
  @Test void delayedMovingCaptureUsesItsHistoricalPoseAndDuplicateCannotReuseEvidence() {
    var c=core();
    var fix=new PoseObservation(new Pose2d(.02,0,Rotation2d.ZERO),.02,.1,"camera");
    assertEquals(.03,Numbers.acceptedShadowVisionAgreement(c,fix,.03),1e-9);
    assertTrue(Double.isNaN(Numbers.acceptedShadowVisionAgreement(c,fix,0)));
  }
  @Test void differentCameraAtSameCaptureCannotBorrowEarlierShadowAcceptance() {
    var c=core();
    var first=new PoseObservation(new Pose2d(.02,0,Rotation2d.ZERO),.02,.1,"rear");
    assertEquals(.03,Numbers.acceptedShadowVisionAgreement(c,first,.03),1e-9);
    var peer=new PoseObservation(new Pose2d(.14,0,Rotation2d.ZERO),.02,.1,"left");
    assertTrue(Double.isNaN(Numbers.acceptedShadowVisionAgreement(c,peer,0)));
  }
}
