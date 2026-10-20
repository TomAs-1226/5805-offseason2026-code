package frc.robot.localization;

import java.util.ArrayDeque;

/** Camera-supported shooting does not certify the independent observer's path/no-tag odometry. */
public final class FreshVisionShot {
  private record Fix(double time,double x,double y,double vx,double vy) {}
  private final ArrayDeque<Fix> fixes=new ArrayDeque<>();
  private record Motion(double time,double vx,double vy) {}
  private record Capture(double time,double x,double y,double disagreement,double sigma) {}
  private final ArrayDeque<Motion> motion=new ArrayDeque<>();
  private final ArrayDeque<Capture> pending=new ArrayDeque<>();
  private String captureStatus="no camera capture";

  /** Coherent measured wheel velocity, on the same robot clock as camera capture timestamps. */
  public void recordMotion(double time,double vx,double vy) {
    if(!finite(time,vx,vy)) {
      motion.clear();pending.clear();fixes.clear();captureStatus="invalid native motion";return;
    }
    if(!motion.isEmpty() && time<=motion.getLast().time()) return;
    motion.addLast(new Motion(time,vx,vy));
    while(motion.size()>128 || time-motion.getFirst().time()>.75) motion.removeFirst();
    consumePending();
  }

  /** Queue a qualified capture until measured motion brackets its actual capture time. */
  public void recordCamera(double capture,double x,double y,double disagreement,double sigma) {
    if(!finite(capture,x,y,disagreement,sigma) || capture<0 || disagreement<0
        || disagreement>.15 || sigma<=0 || sigma>.10
        || x<0 || x>16.541 || y<0 || y>8.069) {
      pending.clear();fixes.clear();captureStatus="camera quality/agreement rejected";return;
    }
    if(!fixes.isEmpty() && capture<=fixes.getLast().time()
        || !pending.isEmpty() && capture<=pending.getLast().time()) return;
    pending.addLast(new Capture(capture,x,y,disagreement,sigma));
    while(pending.size()>8) {pending.removeFirst();fixes.clear();}
    consumePending();
  }

  private void consumePending() {
    while(!pending.isEmpty() && !motion.isEmpty()) {
      Capture c=pending.getFirst();
      if(c.time()>motion.getLast().time()) {captureStatus="waiting for capture-time motion";return;}
      pending.removeFirst();
      Motion velocity=velocityAt(c.time());
      if(velocity==null) {fixes.clear();captureStatus="capture-time motion missing or gapped";continue;}
      record(c.time(),c.x(),c.y(),c.disagreement(),c.sigma(),velocity.vx(),velocity.vy());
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

  /** Only already-filtered real-camera poses, with measured field-relative wheel velocity. */
  public void record(double capture,double x,double y,double disagreement,double sigma,double vx,double vy) {
    if(!finite(capture,x,y,disagreement,sigma,vx,vy) || capture<0 || disagreement<0
        || disagreement>.15 || sigma<=0 || sigma>.10
        || x<0 || x>16.541 || y<0 || y>8.069) { fixes.clear(); return; }
    if(!fixes.isEmpty() && capture<=fixes.getLast().time()) return;
    if(!fixes.isEmpty() && capture-fixes.getLast().time()>.15) fixes.clear();
    fixes.addLast(new Fix(capture,x,y,vx,vy));
    while(fixes.size()>32 || capture-fixes.getFirst().time()>.40) fixes.removeFirst();
  }

  /** Fresh camera position for aiming; ordinary aim/rate/speed/hood/RPM gates still apply. */
  public boolean canAim(double now,double nativeAge,double speed,double faultEpoch) {
    if(fixes.isEmpty() || !finite(now,nativeAge,speed) || nativeAge<0 || nativeAge>.035 || speed<0)
      return false;
    Fix last=fixes.getLast(); double age=now-last.time();
    return age>=0 && age<=.12 && (!Double.isFinite(faultEpoch) || last.time()>faultEpoch);
  }

  /** Check actual camera displacement against measured wheel motion, including moving shots. */
  public boolean canScore(double now,double nativeAge,double speed,double yawRate,double faultEpoch) {
    return scoreBlocker(now,nativeAge,speed,yawRate,faultEpoch).isEmpty();
  }

  public String scoreBlocker(double now,double nativeAge,double speed,double yawRate,double faultEpoch) {
    if(!canAim(now,nativeAge,speed,faultEpoch)) return "fresh camera/native motion unavailable";
    if(!Double.isFinite(yawRate)) return "gyro rate unavailable";
    Fix first=null,previous=null;double expectedX=0,expectedY=0;int count=0;
    for(Fix fix:fixes) {
      if(Double.isFinite(faultEpoch) && fix.time()<=faultEpoch) continue;
      if(first==null) { first=fix;expectedX=fix.x();expectedY=fix.y(); }
      else {
        double dt=fix.time()-previous.time();
        expectedX+=(previous.vx()+fix.vx())*.5*dt;
        expectedY+=(previous.vy()+fix.vy())*.5*dt;
        if(Math.hypot(fix.x()-expectedX,fix.y()-expectedY)>.10) return "camera/wheel motion mismatch";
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
