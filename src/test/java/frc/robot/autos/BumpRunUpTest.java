package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.*;
import java.util.List;
import org.junit.jupiter.api.Test;

class BumpRunUpTest {
  @Test void deployedCrestFollowsExitBrakingWithoutStoppingOrOpeningTheShotGate() {
    for (boolean red : new boolean[] {false, true}) {
      var path = points(false, red, 1);
      var c = BumpTraversal.find(path);
      var guard = new BumpTraversal(path, RoutineStep.BumpMode.DEPLOYED);
      var uphill = guard.update(output(c, 4.2, c.entryProgressM() + 1, false),
          c.centerX() - c.direction() * .3, c.laneY(), c.headingDeg(), 4, true, 0);
      assertEquals(4.2, speed(uphill), 1e-9);
      var descending = guard.update(output(c, 1.4, c.entryProgressM() + 1.4, false),
          c.centerX() + c.direction() * .1, c.laneY(), c.headingDeg(), 4, true, .02);
      assertEquals(4.12, speed(descending), 1e-9, "begin bounded exit braking after the crest");
      assertEquals(c.direction(), Math.signum(descending.vx()));
      assertFalse(descending.shotAllowed()); assertFalse(descending.completionAllowed());
      var level = guard.update(output(c, 1, c.entryProgressM() + 1.6, false),
          c.centerX() + c.direction() * .3, c.laneY(), c.headingDeg(), 0, true, .04);
      assertEquals(4.04, speed(level), 1e-9);
      assertTrue(speed(level) >= .8);
      assertFalse(level.shotAllowed()); assertFalse(level.completionAllowed());
    }
  }
  private static List<PathPoint> points(boolean right, boolean red, int leg) {
    var blue=AutoRoutines.trenchBumpPaths(right,true).get(leg);
    return red ? blue.stream().map(AutoRoutines::flipped).toList() : blue;
  }
  private static PathFollower.Output output(BumpTraversal.Crossing c,double speed,double progress,boolean hold) {
    return new PathFollower.Output(c.direction()*speed,0,c.headingDeg(),false,progress,0,false,hold);
  }
  private static double speed(BumpTraversal.Result r) { return Math.hypot(r.vx(),r.vy()); }
  private static BumpTraversal.Result tick(BumpTraversal guard,BumpTraversal.Crossing c,double t,double requested) {
    return guard.update(output(c,requested,c.entryProgressM(),false),c.entryX(),c.laneY(),
        c.headingDeg(),0,true,t);
  }

  @Test void squarePostGateApproachAcceleratesFasterForBothSidesAlliancesAndCrossingDirections() {
    for(boolean right:new boolean[]{false,true}) for(boolean red:new boolean[]{false,true})
      for(int leg:new int[]{1,4}) {
        var path=points(right,red,leg);var c=BumpTraversal.find(path);var guard=new BumpTraversal(path);
        assertEquals(1.4,speed(tick(guard,c,0,1.4)),1e-9);
        var fast=tick(guard,c,.02,1.4);
        assertEquals(1.54,speed(fast),1e-9);
        assertTrue(speed(fast)>1.4+PathFollower.Limits.DEFAULT.accelMps2()*.02);
        assertEquals(c.direction(),Math.signum(fast.vx()));
        assertTrue(guard.controlsApproach());
        assertFalse(fast.physicalCrossing(),"flat run-up is not an observed incline");
        assertFalse(fast.shotAllowed());assertFalse(fast.completionAllowed());
        assertEquals("RUN UP",guard.status());
      }
  }

  @Test void headingClearanceFreshnessAndEntryProgressCannotBeBypassed() {
    var path=points(false,false,1);var c=BumpTraversal.find(path);
    for(int fault=0;fault<7;fault++) {
      var guard=new BumpTraversal(path);
      guard.update(output(c,1.4,c.entryProgressM()-(fault==0?.05:0),fault==1),
          c.entryX()-c.direction()*(fault==2?.01:0),c.laneY()+(fault==3?.11:0),
          c.headingDeg()+(fault==4?11:0),fault==5?Double.NaN:0,fault!=6,0);
      assertFalse(guard.controlsApproach(),"must not run up for fault "+fault);
    }
  }

  @Test void fasterEntryRequestCarriesOntoFreshInclineWithoutASpeedDrop() {
    var path=points(false,true,1);var c=BumpTraversal.find(path);var guard=new BumpTraversal(path);
    BumpTraversal.Result fast=tick(guard,c,0,1.4);
    for(int i=1;i<=20;i++) fast=tick(guard,c,i*.02,1.4);
    assertEquals(4.2,speed(fast),1e-9);
    var ramp=guard.update(output(c,1.4,c.entryProgressM()+.8,false),
        c.centerX()-c.direction()*.90,c.laneY(),c.headingDeg(),4,true,.42);
    assertTrue(ramp.physicalCrossing());assertFalse(guard.controlsApproach());
    assertTrue(speed(ramp)>=speed(fast));
    assertTrue(speed(ramp)<=BumpTraversal.LOADED_SPEED_MPS);
    assertFalse(ramp.shotAllowed());
  }

  @Test void burstExpiresOnceAndHandsBackSmoothlyWithoutMovingTheEndpoint() {
    var path=points(false,false,1);var c=BumpTraversal.find(path);var guard=new BumpTraversal(path);
    tick(guard,c,0,1.4);
    double previous=1.4;
    for(int i=1;i<=75;i++) {
      var result=tick(guard,c,i*.02,1.4);double next=speed(result);
      assertTrue(next<=BumpTraversal.LOADED_SPEED_MPS+1e-9);
      if(i<30) assertTrue(next-previous<=BumpTraversal.RUNUP_ACCEL_MPS2*.02+1e-9);
      else assertTrue(previous-next<=PathFollower.Limits.DEFAULT.decelMps2()*.02+1e-9);
      if(i>=30) assertNotEquals("RUN UP",guard.status(),"the .60-second burst cannot renew");
      previous=next;
    }
    assertFalse(guard.controlsApproach());assertEquals(1.4,previous,1e-9);
    assertEquals(2.10,path.get(path.size()-1).x(),1e-9);
  }

  @Test void activeFaultStopsAndCannotRearmTheFastAccelerationBudget() {
    var path=points(false,false,1);var c=BumpTraversal.find(path);
    for(int fault=0;fault<6;fault++) {
      var guard=new BumpTraversal(path);tick(guard,c,0,1.4);tick(guard,c,.02,1.4);
      double badTime=fault==5?.01:.04;
      var stopped=guard.update(output(c,1.4,c.entryProgressM(),fault==0),
          c.entryX(),c.laneY()+(fault==1?.11:0),c.headingDeg()+(fault==2?11:0),
          fault==3?Double.NaN:0,fault!=4,badTime);
      if(fault==1) {
        // Off the lane on flat floor: no forward progress, but slide back instead of freezing.
        assertEquals(0,stopped.vx(),1e-9);assertTrue(stopped.vy()<0);assertEquals("RECENTERING",guard.status());
      } else assertEquals(0,speed(stopped),1e-9);
      assertFalse(stopped.shotAllowed());
      var retry=tick(guard,c,fault==5?.04:badTime+.02,1.4);
      assertEquals(PathFollower.Limits.DEFAULT.accelMps2()*.02,speed(retry),1e-9);
      assertEquals("RUN UP HANDOFF",guard.status(),"faults resume ordinary acceleration, not another burst");
    }
  }

  @Test void currentDataAfterControllerDelayKeepsMomentumButCapsIntegrationAndOriginalBurstDuration() {
    for(boolean right:new boolean[]{false,true}) for(boolean red:new boolean[]{false,true})
      for(int leg:new int[]{1,4}) {
        var path=points(right,red,leg);var c=BumpTraversal.find(path);var guard=new BumpTraversal(path);
        tick(guard,c,0,1.4);
        assertEquals(1.54,speed(tick(guard,c,.02,1.4)),1e-9);
        var delayed=tick(guard,c,.14,1.4);
        assertEquals(2.24,speed(delayed),1e-9,"120ms delay uses at most100ms acceleration integration");
        assertEquals(c.direction(),Math.signum(delayed.vx()));
        assertEquals("RUN UP",guard.status());
        assertFalse(delayed.shotAllowed());assertFalse(delayed.completionAllowed());
        assertTrue(speed(delayed)<=BumpTraversal.LOADED_SPEED_MPS);

        var elapsed=tick(guard,c,.62,1.4);
        assertEquals("RUN UP HANDOFF",guard.status(),"the .60s burst expires by actual time, not capped dt");
        assertEquals(1.84,speed(elapsed),1e-9);
        var later=tick(guard,c,1.20,1.4);
        assertEquals(1.44,speed(later),1e-9);
        assertEquals("RUN UP HANDOFF",guard.status(),"remaining momentum is ordinary deceleration, not a new burst");
        var settled=tick(guard,c,1.5,1.4);
        assertEquals(1.4,speed(settled),1e-9);
        assertFalse(guard.controlsApproach(),"a controller delay cannot renew the fast burst");
      }
  }

  @Test void nonfiniteClockStopsAndCannotRenewTheBurstOrForgetTheLastValidTime() {
    var path=points(false,false,1);var c=BumpTraversal.find(path);
    for(double invalid:new double[]{Double.NaN,Double.POSITIVE_INFINITY,Double.NEGATIVE_INFINITY}) {
      var guard=new BumpTraversal(path);tick(guard,c,0,1.4);tick(guard,c,.02,1.4);
      var stopped=tick(guard,c,invalid,1.4);
      assertEquals(0,speed(stopped),1e-9);assertEquals("CLOCK INVALID",guard.status());
      assertFalse(stopped.shotAllowed());assertFalse(stopped.completionAllowed());
      var retry=tick(guard,c,.04,1.4);
      assertEquals(.02*PathFollower.Limits.DEFAULT.accelMps2(),speed(retry),1e-9);
      assertEquals("RUN UP HANDOFF",guard.status());
    }
  }

  @Test void delayedControllerStillStopsForUnknownImuOrLostEntryPrerequisites() {
    var path=points(false,false,1);var c=BumpTraversal.find(path);
    for(int fault=0;fault<3;fault++) {
      var guard=new BumpTraversal(path);tick(guard,c,0,1.4);tick(guard,c,.02,1.4);
      var stopped=guard.update(output(c,1.4,c.entryProgressM(),fault==1),
          c.entryX(),c.laneY(),c.headingDeg(),fault==0?Double.NaN:0,fault!=2,.14);
      assertEquals(0,speed(stopped),1e-9);
      assertFalse(stopped.shotAllowed());assertFalse(stopped.completionAllowed());
      assertEquals("RUN UP CANCELED",guard.status());
    }
  }

  @Test void laneShoveAfterTheRunUpRecentersInsteadOfFreezingTheRoutine() {
    // 2026-10-30 match log: a brownout shove left the deployed robot 12 cm off the lane just
    // after its run-up began, and the cancel then commanded zero for the rest of auto.
    for(boolean right:new boolean[]{false,true}) for(boolean red:new boolean[]{false,true}) {
      var path=points(right,red,1);var c=BumpTraversal.find(path);
      var guard=new BumpTraversal(path,RoutineStep.BumpMode.DEPLOYED);
      double x=c.entryX()+c.direction()*.30;
      var started=guard.update(output(c,3.4,c.entryProgressM()+.30,false),x,c.laneY(),c.headingDeg(),0,true,0);
      assertTrue(speed(started)>0);assertEquals("RUN UP",guard.status());
      double off=c.laneY()+(c.laneY()>4?.12:-.12);
      var shoved=guard.update(output(c,3.4,c.entryProgressM()+.35,false),
          x+c.direction()*.05,off,c.headingDeg(),0,true,.02);
      assertEquals("RECENTERING",guard.status());
      assertEquals(0,shoved.vx(),1e-9,"no forward progress toward the ramp while off the lane");
      assertTrue(shoved.vy()!=0&&Math.signum(shoved.vy())==Math.signum(c.laneY()-off),"slides back toward the lane");
      assertFalse(shoved.shotAllowed());assertFalse(shoved.completionAllowed());
      BumpTraversal.Result resumed=shoved;
      for(int i=2;i<40;i++) resumed=guard.update(output(c,3.4,c.entryProgressM()+.35,false),
          x+c.direction()*.05,c.laneY()+.02,c.headingDeg(),0,true,i*.02);
      assertTrue(c.direction()*resumed.vx()>1,"forward motion resumes once back on the lane: "+guard.status());
    }
  }

  @Test void authorZeroNeverResurrectsRunupAndFlatHandoffPreservesMomentum() {
    var path=points(false,false,1);var c=BumpTraversal.find(path);var guard=new BumpTraversal(path);
    tick(guard,c,0,1.4);
    for(int i=1;i<=20;i++) tick(guard,c,i*.02,1.4);
    var handoff=guard.update(output(c,1.4,c.entryProgressM()+1,false),
        c.centerX()-c.direction()*.50,c.laneY(),c.headingDeg(),0,true,.42);
    assertEquals(4.2-PathFollower.Limits.DEFAULT.decelMps2()*.02,speed(handoff),1e-9);
    assertEquals("RUN UP HANDOFF",guard.status());
    var zero=tick(guard,c,.44,0);
    assertEquals(0,speed(zero),1e-9);assertFalse(guard.controlsApproach());
  }

  @Test void unexpectedInclineCannotStartOrRenewAnUnlatchedRunup() {
    var path=points(false,false,1);var c=BumpTraversal.find(path);var guard=new BumpTraversal(path);
    var unexpected=guard.update(output(c,1.4,c.entryProgressM(),false),
        c.entryX(),c.laneY(),c.headingDeg(),7,true,0);
    assertFalse(guard.controlsApproach());assertFalse(unexpected.completionAllowed());
    assertEquals(1.4,speed(unexpected),1e-9);
    tick(guard,c,.02,1.4);tick(guard,c,.04,1.4);
    var canceled=guard.update(output(c,1.4,c.entryProgressM(),false),
        c.entryX(),c.laneY(),c.headingDeg(),7,true,.06);
    assertEquals(0,speed(canceled),1e-9);
    var resumed=tick(guard,c,.08,1.4);
    assertEquals(.02*PathFollower.Limits.DEFAULT.accelMps2(),speed(resumed),1e-9);
  }

  @Test void wholeBodyClearanceReturnsTheNextTurnAndCollectionGateToTheFollower() {
    for(boolean red:new boolean[]{false,true}) {
      var path=points(false,red,4);var c=BumpTraversal.find(path);var guard=new BumpTraversal(path);
      tick(guard,c,0,1.4);
      for(int i=1;i<=20;i++) tick(guard,c,i*.02,1.4);
      double nextHeading=c.headingDeg()+90;
      var nextGate=new PathFollower.Output(0,0,nextHeading,false,c.exitProgressM()+.1,0,false,true);
      var result=guard.update(nextGate,c.centerX()+c.direction()*1.50,c.laneY(),
          c.headingDeg(),0,true,.42);
      assertFalse(guard.controlsApproach());assertFalse(result.physicalCrossing());
      assertEquals(nextHeading,result.headingDeg(),1e-9,"turn after the ramp must not be pinned to crossing heading");
      assertEquals(0,speed(result),1e-9);assertTrue(result.completionAllowed());
    }
  }

}
