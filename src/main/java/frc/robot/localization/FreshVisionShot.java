package frc.robot.localization;

import java.util.ArrayDeque;

/** Camera-supported shooting does not certify the independent observer's path/no-tag odometry. */
public final class FreshVisionShot {
  private record Fix(double time,double x,double y,double vx,double vy) {}
  private final ArrayDeque<Fix> fixes=new ArrayDeque<>();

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
    if(!canAim(now,nativeAge,speed,faultEpoch) || !Double.isFinite(yawRate)) return false;
    Fix first=null,previous=null;double expectedX=0,expectedY=0;int count=0;
    for(Fix fix:fixes) {
      if(Double.isFinite(faultEpoch) && fix.time()<=faultEpoch) continue;
      if(first==null) { first=fix;expectedX=fix.x();expectedY=fix.y(); }
      else {
        double dt=fix.time()-previous.time();
        expectedX+=(previous.vx()+fix.vx())*.5*dt;
        expectedY+=(previous.vy()+fix.vy())*.5*dt;
        if(Math.hypot(fix.x()-expectedX,fix.y()-expectedY)>.10) return false;
      }
      previous=fix;count++;
    }
    return count>=3 && previous.time()-first.time()>=.20-1e-9;
  }

  public double captureSeconds() { return fixes.isEmpty()?Double.NaN:fixes.getLast().time(); }
  private static boolean finite(double... values) {
    for(double value:values) if(!Double.isFinite(value)) return false;
    return true;
  }
}
