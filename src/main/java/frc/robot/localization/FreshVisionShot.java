package frc.robot.localization;

import java.util.ArrayDeque;

/** Camera-qualified shots with bounded wheel/gyro carry; never certifies autonomous path odometry. */
public final class FreshVisionShot {
  private record Fix(double time,double x,double y,double vx,double vy) {}
  private final ArrayDeque<Fix> fixes=new ArrayDeque<>();
  private record Motion(double time,double vx,double vy) {}
  private record Capture(double time,double x,double y,double disagreement,double sigma) {}
  private final ArrayDeque<Motion> motion=new ArrayDeque<>();
  private final ArrayDeque<Capture> pending=new ArrayDeque<>();
  /** Spatial contradiction only; these never count as qualifying temporal camera evidence. */
  private record Peer(double time,double x,double y) {}
  private final ArrayDeque<Peer> peers=new ArrayDeque<>();
  private String captureStatus="no camera capture";
  private record Delta(double x,double y,double travel) {}
  private Fix carryAnchor;
  private double carryWindowStart=Double.NaN;
  private double invalidBefore=Double.NEGATIVE_INFINITY;
  private double carryInvalidBefore=Double.NEGATIVE_INFINITY;

  /** An uncertain motion model disallows blind carry without erasing real camera evidence. */
  public void invalidateCarryBefore(double epoch) {
    if(!Double.isFinite(epoch)) return;
    carryInvalidBefore=Math.max(carryInvalidBefore,epoch);
    carryAnchor=null;
    peers.removeIf(p->p.time()<=epoch);
  }
  public static final double CARRY_SECONDS=1.5;
  public static final double CARRY_METERS=1.0;

  /*
   * The limits below hold a shot to an aim error, not a fixed length. 10 cm is 2 degrees of bearing
   * at 2.9 m; at 4-5 m the same 2 degrees is 14-18 cm, and the hood and rpm tables barely move over
   * that (0.5 degree, 35 rpm per 15 cm). Fixed at 10 cm, CAMIS Q63 refused every shot past 3.2 m: one
   * hub tag past 2.6 m is modelled worse than 10 cm, so its frames were ignored, and a 10 cm wobble
   * against the wheels voided the rest. Without a hub (setHub not called) every limit stays at its floor.
   */
  /** Aim error the agreement limits allow, rad: 2 degrees. */
  static final double AIM_BUDGET_RAD=.035;
  private double hubX=Double.NaN,hubY=Double.NaN;

  /** The hub being scored on, field metres; the limits scale with the distance to it. */
  public void setHub(double x,double y) {hubX=x;hubY=y;}

  private double hubDistance(double x,double y) {
    return finite(hubX,hubY,x,y)?Math.hypot(x-hubX,y-hubY):Double.NaN;
  }

  /** Camera fixes and wheel motion must agree this well, m: 2 degrees of aim, 10 to 20 cm. */
  static double agreeMeters(double hubDistance) {
    return Double.isFinite(hubDistance)?Math.clamp(AIM_BUDGET_RAD*hubDistance,.10,.20):.10;
  }

  /** A frame modelled worse than this cannot refresh the certificate, m: 10 to 20 cm. */
  static double weakSigmaMeters(double hubDistance) {
    return Double.isFinite(hubDistance)?Math.clamp(.05*hubDistance,.10,.20):.10;
  }

  /** A fix this far from the drivetrain's pose is rejected outright, m: 15 to 25 cm. */
  static double disagreementMeters(double hubDistance) {
    return Double.isFinite(hubDistance)?Math.clamp(.05*hubDistance,.15,.25):.15;
  }

  /** Invalidate pre-disturbance evidence, including when the independent observer was already faulted. */
  public void invalidateBefore(double epoch) {
    if(!Double.isFinite(epoch) || epoch<=invalidBefore) return;
    invalidBefore=epoch;
    fixes.removeIf(f->f.time()<=epoch);
    pending.removeIf(c->c.time()<=epoch);
    peers.removeIf(p->p.time()<=epoch);
    if(carryAnchor!=null && carryWindowStart<=epoch) carryAnchor=null;
  }

  private void clearEvidence() {fixes.clear();pending.clear();peers.clear();carryAnchor=null;}


  /** Coherent measured wheel velocity, on the same robot clock as camera capture timestamps. */
  public void recordMotion(double time,double vx,double vy) {
    if(!finite(time,vx,vy)) {
      motion.clear();clearEvidence();captureStatus="invalid native motion";return;
    }
    if(!motion.isEmpty()) {
      double dt=time-motion.getLast().time();
      if(dt==0) return;
      if(dt<0 || dt>.05+1e-9) {
        motion.clear();clearEvidence();captureStatus="native motion gap or backwards clock";
        if(dt<0) return;
      }
    }
    motion.addLast(new Motion(time,vx,vy));
    while(motion.size()>256 || time-motion.getFirst().time()>2.0) motion.removeFirst();
    consumePending();
  }

  /** Queue a qualified capture until measured motion brackets its actual capture time. */
  public void recordCamera(double capture,double x,double y,double disagreement,double sigma) {
    if(!finite(capture,x,y,disagreement,sigma) || capture<0 || disagreement<0
        || disagreement>disagreementMeters(hubDistance(x,y)) || sigma<=0
        || x<0 || x>16.541 || y<0 || y>8.069) {
      clearEvidence();captureStatus="camera quality/agreement rejected";return;
    }
    if(capture<=invalidBefore) return;
    if(simultaneousConflict(capture,x,y)) return;
    Motion velocity=velocityAt(capture);
    if(ignoreWeakerFrame(capture,x,y,sigma,velocity==null?Double.NaN:velocity.vx(),
        velocity==null?Double.NaN:velocity.vy())) return;
    if(!fixes.isEmpty() && capture<=fixes.getLast().time()
        || !pending.isEmpty() && capture<=pending.getLast().time()) return;
    pending.addLast(new Capture(capture,x,y,disagreement,sigma));
    while(pending.size()>8) {pending.removeFirst();fixes.clear();carryAnchor=null;}
    consumePending();
  }

  private void consumePending() {
    while(!pending.isEmpty() && !motion.isEmpty()) {
      Capture c=pending.getFirst();
      if(c.time()>motion.getLast().time()) {captureStatus="waiting for capture-time motion";return;}
      pending.removeFirst();
      Motion velocity=velocityAt(c.time());
      if(velocity==null) {fixes.clear();carryAnchor=null;captureStatus="capture-time motion missing or gapped";continue;}
      record(c.time(),c.x(),c.y(),c.disagreement(),c.sigma(),velocity.vx(),velocity.vy());
      if(!fixes.isEmpty() && fixes.getLast().time()==c.time()
          && !trajectoryBlocker(invalidBefore).equals("camera/wheel motion mismatch"))
        captureStatus="capture-time motion aligned";
    }
  }

  private Motion velocityAt(double time) {
    Motion before=null;
    for(Motion frame:motion) {
      if(Math.abs(time-frame.time())<1e-9) return frame;
      if(frame.time()>time) {
        if(before==null || frame.time()-before.time()>.05+1e-9) return null;
        double fraction=(time-before.time())/(frame.time()-before.time());
        return new Motion(time,before.vx()+fraction*(frame.vx()-before.vx()),
            before.vy()+fraction*(frame.vy()-before.vy()));
      }
      before=frame;
    }
    return null;
  }

  public String captureStatus() {return captureStatus;}

  /** Equal-time cameras are one temporal sample, but a contradictory peer must revoke it. */
  private boolean simultaneousConflict(double capture,double x,double y) {
    boolean conflict=false;
    double agree=agreeMeters(hubDistance(x,y));
    for(Fix f:fixes) if(capture==f.time() && Math.hypot(x-f.x(),y-f.y())>agree) conflict=true;
    for(Capture c:pending) if(capture==c.time() && Math.hypot(x-c.x(),y-c.y())>agree) conflict=true;
    for(Peer p:peers) if(capture==p.time() && Math.hypot(x-p.x(),y-p.y())>agree) conflict=true;
    if(conflict) {
      invalidateBefore(capture);
      carryAnchor=null;
      captureStatus="simultaneous camera disagreement";
    } else if(velocityAt(capture)!=null) {
      // No future or unbracketed frame enters the cache. Accepted helpers still keep their own
      // monotonic capture rules; a weak peer supplies no certificate, timestamp or motion sample.
      peers.removeIf(p->capture-p.time()>.40);
      boolean duplicate=false;
      for(Peer p:peers) if(p.time()==capture && p.x()==x && p.y()==y) duplicate=true;
      if(!duplicate) peers.addLast(new Peer(capture,x,y));
      while(peers.size()>128) peers.removeFirst();
    }
    return conflict;
  }

  /** Less precise remaining tags cannot refresh a certificate, but are not by themselves a fault. */
  private boolean ignoreWeakerFrame(double capture,double x,double y,double sigma,double vx,double vy) {
    double distance=hubDistance(x,y);
    if(sigma<=weakSigmaMeters(distance)) return false;
    if(!fixes.isEmpty()) {
      Fix last=fixes.getLast();
      double dt=capture-last.time();
      Delta delta=dt>=0?integrate(last.time(),capture):null;
      double expectedX=Double.NaN,expectedY=Double.NaN;
      if(delta!=null) {expectedX=last.x()+delta.x();expectedY=last.y()+delta.y();}
      else if(dt>=0 && dt<=.15 && finite(vx,vy)) {
        expectedX=last.x()+(last.vx()+vx)*.5*dt;
        expectedY=last.y()+(last.vy()+vy)*.5*dt;
      }
      if(Double.isFinite(expectedX) && Math.hypot(x-expectedX,y-expectedY)>agreeMeters(distance)) {
        clearEvidence();invalidateBefore(capture);
        captureStatus="weaker camera contradicts measured motion";
        return true;
      }
    }
    captureStatus="weaker camera frame ignored; prior budgets unchanged";
    return true;
  }

  /** Integrate measured field velocity over complete observed intervals, never a commanded speed. */
  private Delta integrate(double from,double to) {
    if(to<from) return null;
    Motion previous=velocityAt(from),end=velocityAt(to);
    if(previous==null || end==null) return null;
    double x=0,y=0,travel=0;
    for(Motion frame:motion) {
      if(frame.time()<=from || frame.time()>=to) continue;
      double dt=frame.time()-previous.time();
      if(dt>.05+1e-9) return null;
      x+=(previous.vx()+frame.vx())*.5*dt;
      y+=(previous.vy()+frame.vy())*.5*dt;
      travel+=(Math.hypot(previous.vx(),previous.vy())+Math.hypot(frame.vx(),frame.vy()))*.5*dt;
      previous=frame;
    }
    double dt=to-previous.time();
    if(dt>.05+1e-9) return null;
    return new Delta(x+(previous.vx()+end.vx())*.5*dt,
        y+(previous.vy()+end.vy())*.5*dt,
        travel+(Math.hypot(previous.vx(),previous.vy())+Math.hypot(end.vx(),end.vy()))*.5*dt);
  }

  /** Path length, not net displacement; returning to the anchor cannot erase wheel travel. */
  public double carryTravelMeters() {
    if(carryAnchor==null || motion.isEmpty()) return Double.NaN;
    Delta d=integrate(carryAnchor.time(),motion.getLast().time());
    return d==null?Double.NaN:d.travel();
  }

  public double carryAgeSeconds(double now) {
    return carryAnchor==null?Double.NaN:now-carryAnchor.time();
  }

  public boolean usingCarry(double now) {
    return !fixes.isEmpty() && now-fixes.getLast().time()>.12;
  }


  /** Only already-filtered real-camera poses, with measured field-relative wheel velocity. */
  public void record(double capture,double x,double y,double disagreement,double sigma,double vx,double vy) {
    if(!finite(capture,x,y,disagreement,sigma,vx,vy) || capture<0 || disagreement<0
        || disagreement>disagreementMeters(hubDistance(x,y)) || sigma<=0
        || x<0 || x>16.541 || y<0 || y>8.069) { clearEvidence(); return; }
    if(capture<=invalidBefore) return;
    if(simultaneousConflict(capture,x,y)) return;
    if(ignoreWeakerFrame(capture,x,y,sigma,vx,vy)) return;
    if(carryAnchor!=null && capture>carryAnchor.time()) {
      Delta d=integrate(carryAnchor.time(),capture);
      if(d==null) carryAnchor=null;
      else if(Math.hypot(x-carryAnchor.x()-d.x(),y-carryAnchor.y()-d.y())>agreeMeters(hubDistance(x,y))) {
        carryAnchor=null;fixes.clear();
      }
    }
    if(!fixes.isEmpty() && capture<=fixes.getLast().time()) return;
    if(!fixes.isEmpty() && capture-fixes.getLast().time()>.15) fixes.clear();
    fixes.addLast(new Fix(capture,x,y,vx,vy));
    while(fixes.size()>32 || capture-fixes.getFirst().time()>.40) fixes.removeFirst();
    String trajectory=trajectoryBlocker(invalidBefore);
    if(trajectory.equals("camera/wheel motion mismatch")) {
      // Revoke the certificate but retain the contradictory window. Clearing that history would
      // let a continuing velocity bias look acceptable in repeated short, newly anchored windows.
      carryAnchor=null;captureStatus=trajectory;
    } else if(trajectory.isEmpty()) {
      carryAnchor=fixes.getLast();carryWindowStart=fixes.getFirst().time();
    }
  }

  /** Fresh camera position for aiming; ordinary aim/rate/speed/hood/RPM gates still apply. */
  public boolean canAim(double now,double nativeAge,double speed,double faultEpoch) {
    if(fixes.isEmpty() || !finite(now,nativeAge,speed) || nativeAge<0 || nativeAge>.035 || speed<0)
      return false;
    Fix last=fixes.getLast(); double age=now-last.time();
    double epoch=Math.max(invalidBefore,Double.isFinite(faultEpoch)?faultEpoch:Double.NEGATIVE_INFINITY);
    return age>=0 && age<=.12 && last.time()>epoch
        || carryBlocker(now,nativeAge,speed,epoch).isEmpty();
  }

  /** Check actual camera displacement against measured wheel motion, including moving shots. */
  public boolean canScore(double now,double nativeAge,double speed,double yawRate,double faultEpoch) {
    return scoreBlocker(now,nativeAge,speed,yawRate,faultEpoch).isEmpty();
  }

  public String scoreBlocker(double now,double nativeAge,double speed,double yawRate,double faultEpoch) {
    if(!Double.isFinite(yawRate)) return "gyro rate unavailable";
    double epoch=Math.max(invalidBefore,Double.isFinite(faultEpoch)?faultEpoch:Double.NEGATIVE_INFINITY);
    if(canAim(now,nativeAge,speed,epoch) && !fixes.isEmpty() && now-fixes.getLast().time()<=.12) {
      String fresh=trajectoryBlocker(epoch);
      if(fresh.isEmpty()) return "";
      if(fresh.equals("camera/wheel motion mismatch")) {carryAnchor=null;return fresh;}
    }
    return carryBlocker(now,nativeAge,speed,epoch);
  }

  private String carryBlocker(double now,double nativeAge,double speed,double faultEpoch) {
    if(carryAnchor==null) return "camera motion not yet qualified";
    if(carryWindowStart<=Math.max(faultEpoch,carryInvalidBefore)) return "new post-fault camera motion required";
    double age=now-carryAnchor.time();
    if(!finite(now,nativeAge,speed) || speed<0 || nativeAge<0 || nativeAge>.035 || motion.isEmpty())
      return "fresh native motion unavailable";
    double motionAge=now-motion.getLast().time();
    if(motionAge<0 || motionAge>.035) return "native motion history stale";
    if(age<0 || age>CARRY_SECONDS) return "shot odometry time budget exhausted";
    double travel=carryTravelMeters();
    if(!Double.isFinite(travel) || travel>CARRY_METERS) return "shot odometry travel budget exhausted";
    return "";
  }

  private String trajectoryBlocker(double faultEpoch) {
    Fix first=null,previous=null;double expectedX=0,expectedY=0;int count=0;
    for(Fix fix:fixes) {
      if(Double.isFinite(faultEpoch) && fix.time()<=faultEpoch) continue;
      if(first==null) { first=fix;expectedX=fix.x();expectedY=fix.y(); }
      else {
        double dt=fix.time()-previous.time();
        expectedX+=(previous.vx()+fix.vx())*.5*dt;
        expectedY+=(previous.vy()+fix.vy())*.5*dt;
        if(Math.hypot(fix.x()-expectedX,fix.y()-expectedY)>agreeMeters(hubDistance(fix.x(),fix.y())))
          return "camera/wheel motion mismatch";
      }
      previous=fix;count++;
    }
    return count>=3 && previous.time()-first.time()>=.20-1e-9
        ? "" : "collecting post-fault camera motion";
  }

  public double captureSeconds() { return fixes.isEmpty()?Double.NaN:fixes.getLast().time(); }
  private static boolean finite(double... values) {
    for(double value:values) if(!Double.isFinite(value)) return false;
    return true;
  }
}
