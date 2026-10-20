package frc.robot.localization;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;
import frc.robot.aiming.ManualShotReacquisition;

class FreshVisionShotTest {
  private FreshVisionShot cameraQualified(double speed) {
    var gate=new FreshVisionShot();
    for(int i=0;i<=50;i++) {
      double now=1+i*.01;
      gate.recordMotion(now,speed,0);
      if(i>=10 && i%5==0) {
        double capture=now-.08;
        gate.recordCamera(capture,9+speed*(capture-1),4,.02,.06);
      }
    }
    assertTrue(gate.canScore(1.5,0,speed,0,.9));
    return gate;
  }

  @Test void movingAndParkedShotsContinueThroughBriefCameraLossWithoutRefreshingTheCaptureClock() {
    for(double speed:new double[]{0,.6}) {
      var gate=cameraQualified(speed);
      double capture=gate.captureSeconds();
      for(int i=51;i<=140;i++) {
        double now=1+i*.01;
        gate.recordMotion(now,speed,0);
        assertTrue(gate.canAim(now,0,speed,.9),gate.captureStatus());
        assertTrue(gate.canScore(now,0,speed,0,.9),gate.scoreBlocker(now,0,speed,0,.9));
        assertEquals(capture,gate.captureSeconds(),0,"wheel updates never manufacture a camera fix");
      }
      assertTrue(gate.usingCarry(2.4));
    }
  }

  @Test void continuousNativeAndDuplicateCameraUpdatesCannotExtendTheTimeBudget() {
    var gate=cameraQualified(0);
    for(int i=51;i<=200;i++) {
      double now=1+i*.01;
      gate.recordMotion(now,0,0);
      gate.recordCamera(1.42,9,4,.02,.06); // Repeated old capture, not new evidence.
    }
    assertEquals(1.58,gate.carryAgeSeconds(3),1e-9);
    assertFalse(gate.canScore(3,0,0,0,.9));
    assertTrue(gate.scoreBlocker(3,0,0,0,.9).contains("time budget"));
  }

  @Test void returningToTheSameSpotCannotEraseTheCarryTravelBudget() {
    var gate=cameraQualified(.75);
    for(int i=51;i<=180;i++) gate.recordMotion(1+i*.01,i<110?.75:-.75,0);
    assertTrue(gate.carryAgeSeconds(2.8)<FreshVisionShot.CARRY_SECONDS);
    assertTrue(gate.carryTravelMeters()>FreshVisionShot.CARRY_METERS);
    assertFalse(gate.canScore(2.8,0,.75,0,.9));
    assertTrue(gate.scoreBlocker(2.8,0,.75,0,.9).contains("travel budget"));
  }

  @Test void staleUnknownGappedAndBackwardsNativeMotionRevokeCarry() {
    var gate=cameraQualified(.6);
    assertFalse(gate.canScore(1.7,0,.6,0,.9),"a claimed fresh native age cannot replace missing history");
    for(double invalid:new double[]{Double.NaN,Double.POSITIVE_INFINITY,-.1}) {
      gate=cameraQualified(.6);
      gate.recordMotion(1.51,.6,0);
      assertFalse(gate.canScore(1.51,invalid,.6,0,.9));
    }
    gate=cameraQualified(.6);gate.recordMotion(1.51,Double.NaN,0);
    assertFalse(gate.canScore(1.51,0,.6,0,.9));
    gate=cameraQualified(.6);gate.recordMotion(1.60,.6,0);
    assertFalse(gate.canScore(1.60,0,.6,0,.9));
    gate=cameraQualified(.6);gate.recordMotion(1.49,.6,0);
    assertFalse(gate.canScore(1.51,0,.6,0,.9));
  }

  @Test void aNewFaultRejectsOldAndDelayedCameraEvidenceUntilANewTrajectoryIsQualified() {
    var gate=cameraQualified(.6);
    gate.invalidateBefore(1.6);
    for(int i=51;i<=75;i++) gate.recordMotion(1+i*.01,.6,0);
    gate.recordCamera(1.59,9+.6*.59,4,.02,.06);
    assertFalse(gate.canScore(1.75,0,.6,0,.9));
    for(int i=76;i<=105;i++) {
      double now=1+i*.01;
      gate.recordMotion(now,.6,0);
      if(i%5==0) {
        double capture=now-.08;
        gate.recordCamera(capture,9+.6*(capture-1),4,.02,.06);
      }
    }
    assertTrue(gate.canScore(2.05,0,.6,0,1.6));
  }

  @Test void aGoodCameraReturnDoesNotInterruptTheExistingCarryWhileANewWindowBuilds() {
    var gate=cameraQualified(.6);
    for(int i=51;i<=80;i++) gate.recordMotion(1+i*.01,.6,0);
    gate.recordCamera(1.72,9+.6*.72,4,.02,.06);
    assertTrue(gate.canScore(1.8,0,.6,0,.9));
    assertEquals(.38,gate.carryAgeSeconds(1.8),1e-9,"one return frame cannot renew the qualified anchor");
  }

  @Test void aContradictoryOrPoorQualityReturnRevokesTheCarryImmediately() {
    var gate=cameraQualified(.6);
    for(int i=51;i<=80;i++) gate.recordMotion(1+i*.01,.6,0);
    gate.recordCamera(1.72,9+.6*.72+.14,4,.02,.06);
    assertFalse(gate.canScore(1.8,0,.6,0,.9));
    gate=cameraQualified(.6);
    gate.recordCamera(1.45,9+.6*.45,4,.16,.06);
    assertFalse(gate.canScore(1.5,0,.6,0,.9));
  }

  @Test void manualSteeringStillNeedsAnActualNewPostTurnCameraCaptureDuringCarry() {
    var gate=cameraQualified(.6);
    var steering=new ManualShotReacquisition();
    for(int i=51;i<=90;i++) gate.recordMotion(1+i*.01,.6,0);
    steering.update(1.7,true,true,true,gate.captureSeconds(),true);
    steering.update(1.8,true,true,false,gate.captureSeconds(),gate.canAim(1.9,0,.6,.9));
    assertTrue(steering.needsFix());
    gate.recordCamera(1.82,9+.6*.82,4,.02,.06);
    steering.update(1.9,true,true,false,gate.captureSeconds(),gate.canAim(1.9,0,.6,.9));
    assertFalse(steering.needsFix());
    assertFalse(gate.canScore(1.9,0,.6,Double.NaN,.9),"carry never invents a gyro rate");
  }

  @Test void accumulatingCameraWheelContradictionCannotBeMaskedByCarryOrReturnAfterTagLoss() {
    var gate=new FreshVisionShot();
    boolean wasQualified=false,sawMismatch=false;
    for(int i=0;i<=55;i++) {
      double now=1+i*.01;
      gate.recordMotion(now,0,0);
      if(i>=10 && i%5==0) {
        double capture=now-.08;
        gate.recordCamera(capture,14+.3*(capture-1),4,.02,.06);
        sawMismatch|=gate.captureStatus().contains("mismatch");
        wasQualified|=gate.canScore(now,0,0,0,.9);
      }
    }
    assertTrue(wasQualified,"the slow drift must first earn the former carry token");
    assertTrue(sawMismatch,"the complete camera window must expose the accumulating contradiction");
    assertFalse(gate.canScore(1.55,0,0,0,.9));
    for(int i=56;i<=75;i++) {
      double now=1+i*.01;
      gate.recordMotion(now,0,0);
      assertFalse(gate.canScore(now,0,0,0,.9),"dropping tags cannot resurrect rejected evidence");
    }
    for(int i=76;i<=110;i++) {
      double now=1+i*.01;
      gate.recordMotion(now,0,0);
      if(i%5==0) gate.recordCamera(now-.08,14+.3*.47,4,.02,.06);
    }
    assertTrue(gate.canScore(2.1,0,0,0,.9),"a genuinely clean new trajectory may recover");
  }

  @Test void disturbedModelRevokesCarryWithoutErasingQualifiedFreshCameraShots() {
    var gate=cameraQualified(.6);
    for(int i=51;i<=80;i++) {
      double now=1+i*.01;
      gate.recordMotion(now,.6,0);
      // 33 Hz / 80 ms latency keeps capture age below the unchanged 120 ms fresh-only limit.
      if(i<=65 && i%3==0) {
        double capture=now-.08;
        gate.recordCamera(capture,9+.6*(capture-1),4,.02,.06);
      }
      gate.invalidateCarryBefore(now);
      if(i<=65) assertTrue(gate.canScore(now,0,.6,0,.9),"measured camera motion remains usable");
    }
    assertFalse(gate.canScore(1.8,0,.6,0,.9),"disturbed motion cannot borrow the blind carry");
  }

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

  @Test void delayedCameraFramesUseCaptureTimeVelocityDuringFastDirectionChanges() {
    var aligned=new FreshVisionShot();
    var oldPairing=new FreshVisionShot();
    int alignedBlocks=0,oldBlocks=0;
    double latency=.10;
    for(int i=0;i<=250;i++) {
      double now=i*.02;
      double currentV=.74*Math.sin(7*now);
      aligned.recordMotion(now,currentV,0);
      if(i%2!=0 || now<latency) continue;
      double capture=now-latency;
      double x=14+(.74/7)*(1-Math.cos(7*capture));
      aligned.recordCamera(capture,x,4,.03,.07);
      // Reproduce the previous production bug: current wheel velocity on an older image.
      oldPairing.record(capture,x,4,.03,.07,currentV,0);
      if(now>.8) {
        if(!aligned.canScore(now,.01,Math.abs(currentV),0,0)) alignedBlocks++;
        if(!oldPairing.canScore(now,.01,Math.abs(currentV),0,0)) oldBlocks++;
      }
    }
    assertTrue(oldBlocks>=3,"counterexample must reproduce moving-shot interruptions");
    assertEquals(0,alignedBlocks,"capture-aligned motion remains valid through repeated reversals");
  }
  @Test void fractionalCapturesRequireInterpolatedVelocityNotEitherEndpoint() {
    var aligned=new FreshVisionShot();
    var lowerEndpoint=new FreshVisionShot();
    var upperEndpoint=new FreshVisionShot();
    // Analytic constant acceleration isolates interpolation from camera/plant noise. The high
    // acceleration amplifies a half-frame error; this helper test does not claim a safe shot speed.
    double acceleration=20;
    for(int i=0;i<=16;i++) {
      double elapsed=i*.04,now=1+elapsed;
      aligned.recordMotion(now,acceleration*elapsed,0);
      if(elapsed<.10) continue;
      double captureElapsed=elapsed-.10,capture=1+captureElapsed;
      double x=5+.5*acceleration*captureElapsed*captureElapsed;
      aligned.recordCamera(capture,x,4,.02,.06);
      lowerEndpoint.record(capture,x,4,.02,.06,acceleration*(captureElapsed-.02),0);
      upperEndpoint.record(capture,x,4,.02,.06,acceleration*(captureElapsed+.02),0);
    }
    assertTrue(aligned.canScore(1.64,.01,12.8,0,.9),aligned.captureStatus());
    assertFalse(lowerEndpoint.canScore(1.64,.01,12.8,0,.9),
        "borrowing the lower bracket endpoint must fail this counterexample");
    assertFalse(upperEndpoint.canScore(1.64,.01,12.8,0,.9),
        "borrowing the upper bracket endpoint must fail this counterexample");
  }
  @Test void captureWaitsForABracketRatherThanBorrowingTheNewestVelocity() {
    var gate=new FreshVisionShot();
    gate.recordMotion(1,0,0);
    gate.recordCamera(1.01,14,4,.01,.05);
    assertFalse(gate.canAim(1.02,.01,0,.9));
    assertTrue(gate.captureStatus().contains("waiting"));
    gate.recordMotion(1.02,.04,0);
    assertTrue(gate.canAim(1.03,.01,.04,.9));
    assertTrue(gate.captureStatus().contains("aligned"));
  }
  @Test void missingNativeHistoryAndSamplingGapsCannotCertifyACameraFrame() {
    var gate=new FreshVisionShot();
    gate.recordMotion(1,0,0);gate.recordMotion(1.10,0,0);
    gate.recordCamera(1.05,14,4,.01,.05);
    assertFalse(gate.canAim(1.11,.01,0,.9));
    assertTrue(gate.captureStatus().contains("gapped"));
    gate.recordMotion(Double.NaN,0,0);
    assertFalse(gate.canScore(1.11,.01,0,0,.9));
  }
  @Test void captureTimeInterpolationAlsoWorksForNegativeFieldVelocity() {
    var gate=new FreshVisionShot();
    for(int i=0;i<=80;i++) {
      double now=1+i*.01;
      gate.recordMotion(now,-.6,-.2);
      if(i>=10 && i%4==0) {
        double capture=now-.1;
        gate.recordCamera(capture,14-.6*(capture-1),4-.2*(capture-1),.02,.06);
      }
    }
    assertTrue(gate.canScore(1.81,.01,.64,.1,.9),gate.captureStatus());
  }
}
