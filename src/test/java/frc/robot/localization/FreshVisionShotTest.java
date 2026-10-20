package frc.robot.localization;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;
import frc.robot.aiming.ManualShotReacquisition;

class FreshVisionShotTest {
  private FreshVisionShot moving(double vx,double vy,double ax,double ay) {
    var gate=new FreshVisionShot();
    for(int i=0;i<=6;i++) {
      double t=i*.05;
      gate.record(1+t,14+vx*t+.5*ax*t*t,4+vy*t+.5*ay*t*t,.03,.07,
          vx+ax*t,vy+ay*t);
    }
    return gate;
  }
  @Test void bothParkedAndMovingShotsUseRealCameraAndMeasuredVelocity() {
    assertTrue(moving(0,0,0,0).canScore(1.32,.01,0,0,.9));
    assertTrue(moving(1,.4,0,0).canScore(1.32,.01,1.08,.3,.9));
    assertTrue(moving(.2,.1,2,-.5).canScore(1.32,.01,.8,.4,.9));
  }
  @Test void stationaryCameraCannotCertifySpinningWheelsOrWrongMotionDirection() {
    var gate=new FreshVisionShot();
    for(int i=0;i<=6;i++) gate.record(1+i*.05,14,4,.03,.07,1,0);
    assertFalse(gate.canScore(1.32,.01,1,0,.9));
    gate=new FreshVisionShot();
    for(int i=0;i<=6;i++) gate.record(1+i*.05,14+i*.05,4,.03,.07,-1,0);
    assertFalse(gate.canScore(1.32,.01,1,0,.9));
  }
  @Test void cameraLossFutureFixAndStaleNativeFrameCannotCarryThisMode() {
    var gate=moving(1,0,0,0);
    assertFalse(gate.canScore(1.43,.01,1,0,.9));
    assertFalse(gate.canScore(1.29,.01,1,0,.9));
    assertFalse(gate.canScore(1.32,.036,1,0,.9));
    assertFalse(gate.canScore(1.32,-.01,1,0,.9));
    assertFalse(gate.canScore(1.32,.01,Double.NaN,0,.9));
    assertFalse(gate.canScore(1.32,.01,1,Double.NaN,.9));
  }
  @Test void preImpactHistoryCannotSatisfyPostImpactChecks() {
    var gate=moving(0,0,0,0);
    assertFalse(gate.canScore(1.32,.01,0,0,1.15));
    gate.record(1.35,14,4,.01,.05,0,0);gate.record(1.4,14,4,.01,.05,0,0);
    assertTrue(gate.canScore(1.42,.01,0,0,1.15));
  }
  @Test void badQualityOrDisagreeingFixRevokesFreshVisionImmediately() {
    var gate=moving(0,0,0,0);gate.record(1.31,14,4,.16,.05,0,0);
    assertFalse(gate.canAim(1.32,.01,0,.9));
    gate=moving(0,0,0,0);gate.record(1.31,14,4,.01,.101,0,0);
    assertFalse(gate.canScore(1.32,.01,0,0,.9));
    gate=moving(0,0,0,0);gate.record(1.31,Double.NaN,4,.01,.05,0,0);
    assertFalse(gate.canAim(1.32,.01,0,.9));
  }
  @Test void captureGapsAndDuplicateFramesCannotManufactureAMotionWindow() {
    var gate=new FreshVisionShot();
    for(int i=0;i<20;i++) gate.record(1,14,4,.01,.05,0,0);
    assertFalse(gate.canScore(1.02,.01,0,0,.9));
    gate=moving(0,0,0,0);gate.record(1.5,14,4,.01,.05,0,0);
    assertFalse(gate.canScore(1.52,.01,0,0,.9));
  }
  @Test void manualTurnStillNeedsANewPostTurnCameraCapture() {
    var gate=moving(0,0,0,0);var steering=new ManualShotReacquisition();
    steering.update(1.32,true,true,true,gate.captureSeconds(),true);
    steering.update(1.33,true,true,false,gate.captureSeconds(),true);
    assertTrue(steering.needsFix());
    gate.record(1.35,14,4,.01,.05,0,0);
    steering.update(1.37,true,true,false,gate.captureSeconds(),true);
    assertFalse(steering.needsFix());
  }
}
