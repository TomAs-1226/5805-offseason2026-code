package frc.robot.managers;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.config.FeatureFlags;
import frc.robot.conveyor.Conveyor;
import frc.robot.deploy.Deploy;
import frc.robot.feeder.Feeder;
import frc.robot.hood.Hood;
import frc.robot.hub.HubActivity;
import frc.robot.intake.Intake;
import frc.robot.shooter.Shooter;
import frc.robot.shooter.ShooterConfig;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/** Real manager transitions with ready mechanisms: pose loss and tilt must stop normal transport. */
class PoseShotWaitTest {

  @Test
  void heldRtManualYawKeepsWheelGoalPausesFeedAndNeedsNewFixEvenWithCancellationOff() {
    var steering = new frc.robot.aiming.ManualShotReacquisition();
    FeatureFlags.CANCEL_IN_PROGRESS_SHOT.getAsBoolean();
    var cancel = NetworkTableInstance.getDefault().getEntry("/FeatureFlags/CancelInProgressShot");
    cancel.setBoolean(false);
    robot.holdShoot(false);
    robot.holdScore(false);
    robot.holdShuttle(false);
    robot.holdForceShoot(false);
    robot.holdManualShuttle(false);
    robot.setNormalScoreSteeringGuards(steering::turning, steering::needsFix);
    shooter.measuredRpm = Double.NaN;
    healthy = headingReady = true;
    hood.ready = true;
    pitchDeg = rollDeg = 0;
    robot.setScoringDistanceMeters(2.79);
    try {
      robot.holdShoot(true); // the normal RT binding, not the force/score-only helpers
      tick();
      tick();
      assertEquals(RobotManagerState.SCORE, robot.getState());
      assertTrue(feeder.shooting);
      double shotRps = shooter.target;
      assertTrue(shotRps * 60 > ShooterConfig.IDLE_RPM);

      steering.update(1, true, robot.normalScoreHeld(), true, .9, true);
      tick();
      assertEquals(RobotManagerState.PREPARE_SCORE, robot.getState());
      assertEquals("MANUAL TURN", robot.blockedBy());
      assertFalse(feeder.shooting);
      assertEquals(shotRps, shooter.target, 1e-12, "manual yaw pauses transport, not the flywheel");
      tick();
      assertEquals(shotRps, shooter.target, 1e-12, "held RT keeps requesting the same shot each loop");

      steering.update(1.01, true, robot.normalScoreHeld(), false, .9, true);
      tick();
      assertEquals("NEW TAG FIX", robot.blockedBy());
      assertFalse(feeder.shooting);
      assertEquals(shotRps, shooter.target, 1e-12);
      steering.update(1.02, true, robot.normalScoreHeld(), false, 1.015, false);
      tick();
      assertFalse(feeder.shooting, "a disagreeing fix cannot restart the volley");
      steering.update(1.04, true, robot.normalScoreHeld(), false, 1.03, true);
      headingReady = false;
      tick();
      assertEquals("HEADING", robot.blockedBy());
      assertFalse(feeder.shooting, "new vision does not bypass the existing raw heading gate");
      headingReady = true;
      hood.ready = false;
      tick();
      assertEquals("HOOD", robot.blockedBy());
      assertFalse(feeder.shooting);
      hood.ready = true;
      tick();
      assertEquals(RobotManagerState.SCORE, robot.getState());
      assertTrue(feeder.shooting, "release plus post-turn vision resumes the same held request");
      robot.holdShoot(false);
      tick();
      assertEquals(RobotManagerState.IDLE, robot.getState());
      assertFalse(feeder.shooting);
    } finally {
      robot.holdShoot(false);
      robot.setNormalScoreSteeringGuards(() -> false, () -> false);
      cancel.setBoolean(true);
      hood.ready = healthy = headingReady = true;
      tick();
    }
  }
  @Test
  void heldNormalShotKeepsTransportRunningThroughMovingTagDropoutThenStopsOnReleaseOrExpiredCarry() {
    var gate=new frc.robot.localization.FreshVisionShot();
    double[] now={1.5};
    for(int i=0;i<=50;i++) {
      double t=1+i*.01;
      gate.recordMotion(t,.6,0);
      if(i>=10 && i%5==0) {
        double capture=t-.08;
        gate.recordCamera(capture,9+.6*(capture-1),4,.02,.06);
      }
    }
    robot.holdShoot(false);
    robot.holdScore(false);
    robot.holdShuttle(false);
    robot.holdForceShoot(false);
    robot.holdManualShuttle(false);
    robot.setLocalization(()->gate.canAim(now[0],0,.6,.9),()->gate.canScore(now[0],0,.6,0,.9));
    healthy=headingReady=hood.ready=true;
    pitchDeg=rollDeg=0;
    shooter.measuredRpm=Double.NaN;
    robot.setScoringDistanceMeters(2.79);
    try {
      robot.holdShoot(true);
      tick();tick();
      assertEquals(RobotManagerState.SCORE,robot.getState());
      double target=shooter.target;
      for(int i=51;i<=130;i++) {
        now[0]=1+i*.01;
        gate.recordMotion(now[0],.6,0); // No camera frames during this moving volley.
        tick();
        assertEquals(RobotManagerState.SCORE,robot.getState(),"tag loss alone must not pause a qualified volley");
        assertTrue(feeder.shooting);
        assertEquals(target,shooter.target,1e-12);
      }
      robot.holdShoot(false);tick();
      assertEquals(RobotManagerState.IDLE,robot.getState());
      assertFalse(feeder.shooting,"odometry carry cannot latch the shot on");
      robot.holdShoot(true);tick();tick();
      assertTrue(feeder.shooting);
      for(int i=131;i<=205;i++) {
        now[0]=1+i*.01;
        gate.recordMotion(now[0],.6,0);
        tick();
      }
      assertEquals(RobotManagerState.PREPARE_SCORE,robot.getState());
      assertFalse(feeder.shooting,"unbounded camera-free motion must not remain a trusted shot");
      assertEquals(target,shooter.target,1e-12,"lost confidence preserves prespin");
    } finally {
      robot.holdShoot(false);
      robot.setLocalization(()->healthy,()->healthy);
      tick();
    }
  }
  private static boolean healthy;
  private static boolean headingReady;
  private static boolean inAllianceZone = true;
  private static ControlledHubActivity controlledHub;
  private static double pitchDeg;
  private static double rollDeg;
  private static double manualSpeedMps = Double.NaN;
  private static double manualTurnRateRadps = Double.NaN;
  private static RecordingFeeder feeder;
  private static HopperManager hopper;
  private static RobotManager robot;
  private static ReadyShooter shooter;
  private static ReadyHood hood;

  private static class ReadyShooter extends Shooter {
    double target;
    double feedforward;
    double measuredRpm = Double.NaN;
    int stopCalls;
    @Override public void idle() { stopCalls++; target = feedforward = 0.0; super.idle(); }
    @Override public void setTarget(double rps) { target = rps; }
    @Override public void setFeedforwardAmps(double amps) { feedforward = amps; }
    @Override public double getVelocityRps() {
      return Double.isNaN(measuredRpm) ? target : measuredRpm / 60.0;
    }
  }

  private static class ReadyHood extends Hood {
    double requestedAngle;
    boolean ready = true;
    @Override public boolean atGoal() { return ready; }
    @Override public boolean atGoal(double toleranceDeg) { return ready; }
    @Override public void setAngleDeg(double angleDeg) { requestedAngle = angleDeg; }
  }

  private static class RecordingFeeder extends Feeder {
    boolean shooting;
    @Override public void shoot() { shooting = true; }
    @Override public void idle() { shooting = false; }
    @Override public void intaking() { shooting = false; }
    @Override public void ballFilling() { shooting = false; }
  }

  @BeforeAll
  static void setUp() throws Exception {
    assertTrue(HAL.initialize());
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.notifyNewData();
    Thread.sleep(100);
    feeder = new RecordingFeeder();
    hopper = new HopperManager(new Deploy(), new Intake(), new Conveyor(), feeder,
        () -> false, () -> true);
    shooter = new ReadyShooter();
    hood = new ReadyHood();
    controlledHub = new ControlledHubActivity();
    robot = new RobotManager(hopper, hood, shooter, controlledHub);
    robot.setAutoWarmup(() -> false);
    robot.setLocalization(() -> healthy, () -> healthy);
    robot.setChassisInclination(() -> pitchDeg, () -> rollDeg);
    robot.setMeasuredChassisSpeedMps(() -> manualSpeedMps);
    robot.setMeasuredChassisTurnRateRadps(() -> manualTurnRateRadps);
    robot.setAimingStatus(new AimingStatus() {
      @Override public boolean atGoal(double seconds) { return headingReady; }
      @Override public boolean movingBeyondSafeSpeed() { return false; }
      @Override public boolean driverStillDecidingSotm() { return false; }
      @Override public boolean nearGoalAngle(double toleranceDeg) { return true; }
      @Override public boolean isMoving() { return false; }
      @Override public boolean inAllianceZone() { return inAllianceZone; }
      @Override public boolean inSafeFeedingLocation() { return true; }
      @Override public boolean nearTrench() { return false; }
      @Override public boolean imuAccelerationLowEnoughToShoot() { return true; }
      @Override public double distanceToHubM() { return 2.79; }
      @Override public double distanceToFeedTargetM() { return 8.71; }
    });
  }

  private static class ControlledHubActivity extends HubActivity {
    double matchSeconds = Double.NaN;
    double observedArrivalDelay;
    @Override public boolean willBeActiveIn(double seconds) {
      observedArrivalDelay = seconds;
      return Double.isNaN(matchSeconds) || HubActivity.arrivalIsActive(
          matchSeconds, seconds, java.util.Optional.of(true));
    }
  }

  private void resetHeldTest() {
    robot.setDefending(false);
    robot.holdShoot(false); robot.holdScore(false); robot.holdShuttle(false);
    robot.holdForceShoot(false); robot.holdManualShuttle(false);
    robot.setAutoWarmup(() -> false);
    robot.setLocalization(() -> healthy, () -> healthy);
    robot.setNormalScoreSteeringGuards(() -> false, () -> false);
    healthy = headingReady = hood.ready = true;
    pitchDeg = rollDeg = 0;
    shooter.measuredRpm = Double.NaN;
    inAllianceZone = true;
    controlledHub.matchSeconds = Double.NaN;
    robot.setScoringDistanceMeters(2.79);
    robot.setFeedingDistanceMeters(8.71);
    robot.idleRequest();
    tick();
  }

  @Test
  void heldRtPrespinsBeforeShiftAndStartsWithoutRepressAtPredictedArrival() {
    resetHeldTest();
    FeatureFlags.CANCEL_IN_PROGRESS_SHOT.getAsBoolean();
    var cancel = NetworkTableInstance.getDefault().getEntry("/FeatureFlags/CancelInProgressShot");
    cancel.setBoolean(false);
    try {
      robot.setScoringDistanceMeters(1.36);
      controlledHub.matchSeconds = 55.0;
      robot.holdShoot(true);
      tick(); tick();
      assertEquals(RobotManagerState.PREPARE_SCORE, robot.getState());
      assertTrue(shooter.target * 60 > ShooterConfig.IDLE_RPM, "RT prespins before activation");
      assertFalse(feeder.shooting);
      assertEquals("HUB OFF", robot.blockedBy());
      double nearDelay = ShooterConfig.DISTANCE_TO_SCORE_TOF.get(1.36)
          + ShooterConfig.FEEDER_TO_SHOOTER_TRAVEL_TIME;
      assertEquals(nearDelay, controlledHub.observedArrivalDelay, 1e-9);
      controlledHub.matchSeconds = 58.0 - nearDelay - .01;
      tick(); assertFalse(feeder.shooting);
      controlledHub.matchSeconds = 58.0 - nearDelay + .01;
      tick(); tick();
      assertEquals(RobotManagerState.SCORE, robot.getState());
      assertTrue(feeder.shooting, "the same held RT starts automatically at the arrival window");
      controlledHub.matchSeconds = 83.0 - nearDelay + .01;
      tick();
      assertEquals(RobotManagerState.PREPARE_SCORE, robot.getState());
      assertFalse(feeder.shooting, "end-shift cutoff is mandatory even with optional cancellation off");
      assertTrue(shooter.target * 60 > ShooterConfig.IDLE_RPM);
      robot.holdShoot(false); tick();
      assertEquals(RobotManagerState.IDLE, robot.getState());
    } finally { cancel.setBoolean(true); resetHeldTest(); }
  }

  @Test
  void heldRtRecomputesTimeOfFlightAsDistanceChanges() {
    resetHeldTest();
    try {
      controlledHub.matchSeconds = 56.65;
      robot.setScoringDistanceMeters(1.36);
      robot.holdShoot(true); tick(); tick();
      assertFalse(feeder.shooting);
      double nearDelay = controlledHub.observedArrivalDelay;
      robot.setScoringDistanceMeters(5.5); tick(); tick();
      assertTrue(controlledHub.observedArrivalDelay > nearDelay);
      assertEquals(1.348 + ShooterConfig.FEEDER_TO_SHOOTER_TRAVEL_TIME,
          controlledHub.observedArrivalDelay, 1e-9);
      assertEquals(RobotManagerState.SCORE, robot.getState());
      assertTrue(feeder.shooting);
    } finally { resetHeldTest(); }
  }

  @Test
  void heldRtChangesBetweenHubAndShuttleAcrossZonesAndWaitsWithoutPose() {
    resetHeldTest();
    try {
      robot.holdShoot(true); tick(); tick();
      assertEquals(RobotManagerState.SCORE, robot.getState());
      inAllianceZone = false; tick();
      assertEquals(RobotManagerState.PREPARE_FEED, robot.getState());
      assertFalse(feeder.shooting, "a target-mode transition must recheck the new shot");
      tick(); tick();
      assertEquals(RobotManagerState.FEED, robot.getState());
      assertTrue(feeder.shooting);
      healthy = false; tick();
      assertEquals(RobotManagerState.PREPARE_FEED, robot.getState());
      assertFalse(feeder.shooting);
      inAllianceZone = true; tick();
      assertEquals(RobotManagerState.PREPARE_FEED, robot.getState(),
          "no blind zone decision is made while localization is unavailable");
      healthy = true; tick(); tick(); tick();
      assertEquals(RobotManagerState.SCORE, robot.getState());
      assertTrue(feeder.shooting);
      robot.holdShoot(false); tick();
      assertEquals(RobotManagerState.IDLE, robot.getState());

      inAllianceZone = false;
      healthy = false;
      robot.holdShoot(true); tick();
      assertFalse(feeder.shooting, "a press without any trusted pose is prespin only");
      assertEquals(RobotManagerState.PREPARE_SCORE, robot.getState());
      healthy = true; tick(); tick(); tick();
      assertEquals(RobotManagerState.FEED, robot.getState(), "recovery chooses the correct zone");
    } finally { resetHeldTest(); }
  }

  @Test
  void defendingStopsTheActualShooterSuppressesRequestsAndRestoresWarmIdleOnExit() {
    resetHeldTest();
    try {
      robot.holdShoot(true); tick(); tick();
      assertTrue(feeder.shooting);
      int previousStops = shooter.stopCalls;
      robot.setDefending(true); tick();
      assertEquals(RobotManagerState.IDLE, robot.getState());
      assertEquals(0, shooter.target, 1e-9);
      assertEquals(0, shooter.feedforward, 1e-9);
      assertTrue(shooter.stopCalls > previousStops, "defense calls the actual zero-target shooter API");
      assertFalse(feeder.shooting);
      robot.holdShoot(true); robot.warmupScoreRequest(); robot.forceShootRequest(); tick();
      assertEquals(RobotManagerState.IDLE, robot.getState());
      assertEquals(0, shooter.target, 1e-9);
      assertFalse(feeder.shooting);
      robot.setDefending(false); tick();
      assertEquals(RobotManagerState.IDLE, robot.getState(), "suppressed requests do not latch across defense");
      assertEquals(ShooterConfig.IDLE_RPM, shooter.target * 60, 1e-9);
    } finally { resetHeldTest(); }
  }

  private void tick() {
    robot.periodic();
    hopper.periodic();
  }

  private void tickAfter(double seconds) {
    SimHooks.stepTimingAsync(seconds);
    tick();
  }

  @Test
  void explicitManualShuttleUsesFixedFeedTuneWithoutPoseAndStopsOnReleaseOrLostReadiness() {
    robot.holdScore(false);
    robot.holdShoot(false);
    robot.holdShuttle(false);
    robot.holdForceShoot(false);
    robot.holdManualShuttle(false);
    healthy = headingReady = false;
    pitchDeg = rollDeg = 0;
    manualSpeedMps = 0;
    manualTurnRateRadps = 0;
    shooter.measuredRpm = Double.NaN;
    var trim = NetworkTableInstance.getDefault().getEntry(ShooterConfig.FEED_RPM_TRIM_KEY);
    double oldTrim = trim.getDouble(1.0);
    trim.setDouble(1.1);
    try {
      robot.setFeedingDistanceMeters(6.0); // Manual mode must not use this live distance.
      robot.holdManualShuttle(true);
      tick();
      tick();
      assertEquals(RobotManagerState.FALLBACK_FEED, robot.getState());
      assertEquals(2530.0, shooter.target * 60.0, 1e-9, "fixed2300RPM knot applies savedfeedtrim once");
      assertEquals(40.0, hood.requestedAngle, 1e-9,
          "manual shuttle uses the fixed 8.71 m hood knot alongside its RPM");
      assertTrue(feeder.shooting, "explicit stationary manualaim does not borrow an unknown pose");

      manualSpeedMps = .201;
      tick();
      assertEquals(RobotManagerState.PREPARE_FALLBACK_FEED, robot.getState());
      assertEquals("STOP TO SHUTTLE", robot.blockedBy());
      assertFalse(feeder.shooting);
      manualSpeedMps = 0;
      shooter.measuredRpm = 1800;
      tick();
      assertEquals("SPIN-UP", robot.blockedBy());
      assertFalse(feeder.shooting);
      shooter.measuredRpm = Double.NaN;
      tick();
      tick();
      assertTrue(feeder.shooting, "the sameheld manualrequest resumes after recovery");
      hood.ready = false;
      tick();
      assertFalse(feeder.shooting);
      assertEquals("HOOD", robot.blockedBy());
      hood.ready = true;
      robot.holdManualShuttle(false);
      tick();
      assertEquals(RobotManagerState.IDLE, robot.getState());
      assertFalse(feeder.shooting);
    } finally {
      trim.setDouble(oldTrim);
      robot.setFeedingDistanceMeters(8.71);
      shooter.measuredRpm = Double.NaN;
      manualSpeedMps = Double.NaN;
      manualTurnRateRadps = Double.NaN;
      healthy = headingReady = hood.ready = true;
      robot.holdManualShuttle(false);
      tick();
    }
  }

  @Test
  void manualShuttleAndYFallbackRejectUnknownMotionTiltAndAutonomous() throws Exception {
    robot.holdScore(false);
    robot.holdShoot(false);
    robot.holdShuttle(false);
    robot.holdForceShoot(false);
    healthy = headingReady = false;
    pitchDeg = rollDeg = 0;
    shooter.measuredRpm = Double.NaN;
    manualTurnRateRadps = 0;
    try {
      manualSpeedMps = Double.NaN;
      robot.holdShuttle(true);
      tick();
      assertEquals(RobotManagerState.PREPARE_FALLBACK_FEED, robot.getState());
      assertEquals("DRIVE SPEED UNKNOWN", robot.blockedBy());
      assertFalse(feeder.shooting, "Y fallback never invents stationary motion");
      robot.holdShuttle(false);
      for (double invalid : new double[] {Double.NaN, Double.POSITIVE_INFINITY, -.1}) {
        manualSpeedMps = invalid;
        robot.holdManualShuttle(true);
        tick();
        assertEquals("DRIVE SPEED UNKNOWN", robot.blockedBy());
        assertFalse(feeder.shooting);
        robot.holdManualShuttle(false);
      }
      manualSpeedMps = .2;
      for (double invalid : new double[] {Double.NaN, Double.POSITIVE_INFINITY}) {
        manualTurnRateRadps = invalid;
        robot.holdManualShuttle(true);
        tick();
        assertEquals("DRIVE SPEED UNKNOWN", robot.blockedBy());
        assertFalse(feeder.shooting);
        robot.holdManualShuttle(false);
      }
      for (double turning : new double[] {-.351, .351}) {
        manualTurnRateRadps = turning;
        robot.holdManualShuttle(true);
        tick();
        assertEquals("STOP TO SHUTTLE", robot.blockedBy());
        assertFalse(feeder.shooting);
        robot.holdManualShuttle(false);
      }
      manualTurnRateRadps = -.35;
      robot.holdManualShuttle(true);
      pitchDeg = 6;
      tick();
      assertEquals("ROBOT TILTED", robot.blockedBy());
      assertFalse(feeder.shooting);
      pitchDeg = Double.NaN;
      tick();
      assertEquals("IMU NOT READY", robot.blockedBy());
      assertFalse(feeder.shooting);
      pitchDeg = 0;
      tick();
      tick();
      assertTrue(feeder.shooting, "exactstationary boundary is accepted");
      DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
      DriverStationSim.notifyNewData();
      Thread.sleep(100);
      tick();
      assertEquals(RobotManagerState.IDLE, robot.getState(), "manualshuttle cannot latch intoauto");
      assertFalse(feeder.shooting);
      robot.holdManualShuttle(true);
      tick();
      assertEquals(RobotManagerState.IDLE, robot.getState());
    } finally {
      DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
      DriverStationSim.notifyNewData();
      Thread.sleep(100);
      pitchDeg = rollDeg = 0;
      manualSpeedMps = Double.NaN;
      manualTurnRateRadps = Double.NaN;
      healthy = headingReady = true;
      robot.holdManualShuttle(false);
      robot.holdShuttle(false);
      tick();
    }
  }

  @Test
  void boundedRecoveryAssistsSpinupButVanishesAtSpeedAndOnRelease() {
    robot.holdScore(false);
    robot.holdShuttle(false);
    robot.holdForceShoot(false);
    healthy = true;
    headingReady = true;
    pitchDeg = rollDeg = 0;
    robot.setScoringDistanceMeters(2.79);
    shooter.measuredRpm = 900;
    try {
      robot.holdScore(true);
      tick();
      assertEquals(RobotManagerState.PREPARE_SCORE, robot.getState());
      assertEquals(18.0, shooter.feedforward, 1e-9);
      assertFalse(feeder.shooting, "extra recovery torque never bypasses feeding readiness");
      shooter.measuredRpm = 1600;
      healthy = false; // Keep preparation while independently observing overspeed assistance.
      tick();
      assertEquals(0.0, shooter.feedforward, 1e-9);
      robot.holdScore(false);
      tick();
      assertEquals(0.0, shooter.feedforward, 1e-9, "release clears the entire practice recovery request");
    } finally {
      robot.holdScore(false);
      shooter.measuredRpm = Double.NaN;
      healthy = true;
      tick();
    }
  }

  @Test
  void heldShuttleMatchesDistanceHoodAndRpmWithoutInheritingScoringOffset() {
    robot.holdScore(false);
    robot.holdShuttle(false);
    robot.holdForceShoot(false);
    healthy = headingReady = true;
    pitchDeg = rollDeg = 0;
    shooter.measuredRpm = Double.NaN;
    var offset = NetworkTableInstance.getDefault().getEntry(ShooterConfig.HOOD_OFFSET_KEY);
    offset.setDouble(-5);
    try {
      robot.setFeedingDistanceMeters(6.0);
      robot.holdShuttle(true);
      tick();
      assertEquals(35.0, hood.requestedAngle, 1e-9);
      assertEquals(ShooterConfig.feedingRpm(6.0), shooter.target * 60, 1e-9);
      for (double distance : new double[] {7.355, 8.71, 13.6}) {
        robot.setFeedingDistanceMeters(distance);
        tick();
        assertEquals(frc.robot.hood.HoodConfig.DISTANCE_TO_FEED_DEG.get(distance),
            hood.requestedAngle, 1e-9);
        assertEquals(ShooterConfig.feedingRpm(distance), shooter.target * 60, 1e-9);
      }
    } finally {
      offset.setDouble(0);
      robot.setFeedingDistanceMeters(8.71);
      robot.holdShuttle(false);
      tick();
    }
  }

  @Test
  void normalScoreCannotBorrowActiveReadinessAndPausesPersistentSpeedErrorEvenWithCancellationOff()
      throws Exception {
    FeatureFlags.CANCEL_IN_PROGRESS_SHOT.getAsBoolean();
    var cancel = NetworkTableInstance.getDefault().getEntry("/FeatureFlags/CancelInProgressShot");
    cancel.setBoolean(false);
    robot.holdScore(false);
    robot.holdShuttle(false);
    robot.holdForceShoot(false);
    shooter.measuredRpm = Double.NaN;
    healthy = true;
    headingReady = true;
    pitchDeg = 0;
    rollDeg = 0;
    robot.setScoringDistanceMeters(2.79);
    try {
      SimHooks.pauseTiming();
      robot.holdScore(true);
      tick();
      tickAfter(.02);
      assertEquals(RobotManagerState.SCORE, robot.getState());
      double intendedRpm = 1560.0 * ShooterConfig.DEFAULT_SCORE_RPM_TRIM
          + ShooterConfig.DEFAULT_SCORE_RPM_OFFSET;
      assertEquals(intendedRpm, shooter.target * 60.0, 1e-9);
      assertTrue(feeder.shooting);
      // The instantaneous fake wheel reaches its new target before real hardware could. First
      // establish one stable command beyond the 66ms anti-idle-readiness guard; otherwise that
      // guard correctly pauses on the first bad sample, before falling debounce can bridge it.
      tickAfter(.10);
      shooter.measuredRpm = intendedRpm - 250.0; // −250: outside both scoring and simulation preparation windows.
      healthy = false;
      tickAfter(.02);
      assertEquals(RobotManagerState.PREPARE_SCORE, robot.getState());
      healthy = true;
      tickAfter(.02); // The old active debounce is still true after a one-tick pose interruption.
      assertEquals(RobotManagerState.PREPARE_SCORE, robot.getState(),
          "raw preparation readiness must not borrow the looser active-speed answer");
      assertEquals("SPIN-UP", robot.blockedBy());
      assertFalse(feeder.shooting);
      shooter.measuredRpm = intendedRpm;
      tickAfter(.02);
      assertEquals(RobotManagerState.SCORE, robot.getState(), "held RT resumes at the intended speed");

      shooter.measuredRpm = intendedRpm + 262.0; // Recorded normal SCORE had +262 RPM, inside the former ±300 gate.
      tickAfter(.02);
      assertEquals(RobotManagerState.SCORE, robot.getState(), "one noisy sample keeps the falling debounce");
      tickAfter(.08);
      assertEquals(RobotManagerState.PREPARE_SCORE, robot.getState(),
          "persistent overspeed cannot continue feeding with cancellation disabled");
      assertFalse(feeder.shooting);
      shooter.measuredRpm = intendedRpm;
      tickAfter(.02);
      assertEquals(RobotManagerState.SCORE, robot.getState());

      shooter.measuredRpm = intendedRpm - 200.0; // −200 RPM: moderate loaded loss previously fed indefinitely.
      tickAfter(.02);
      assertEquals(RobotManagerState.SCORE, robot.getState());
      tickAfter(.08);
      assertEquals(RobotManagerState.PREPARE_SCORE, robot.getState(),
          "sustained moderate droop must pause feeding even when cancellation is off");
      assertFalse(feeder.shooting);
      tickAfter(.10);
      assertEquals(RobotManagerState.PREPARE_SCORE, robot.getState(),
          "a still-slow wheel must remain paused");
      shooter.measuredRpm = intendedRpm - 250.0;
      tickAfter(.02);
      assertEquals(RobotManagerState.PREPARE_SCORE, robot.getState());
      shooter.measuredRpm = intendedRpm;
      tickAfter(.02);
      assertEquals(RobotManagerState.SCORE, robot.getState());
      robot.holdScore(false);
      tick();
      assertEquals(RobotManagerState.IDLE, robot.getState());
      assertFalse(feeder.shooting);
    } finally {
      try {
        shooter.measuredRpm = Double.NaN;
        cancel.setBoolean(true);
        robot.holdScore(false);
        tick();
      } finally {
        SimHooks.resumeTiming();
      }
    }
  }

  @Test
  void heldForceUsesFixedCloseTargetsAndRecoversSpeedWithoutPoseOrHeading() throws Exception {
    robot.holdScore(false);
    robot.holdShuttle(false);
    robot.holdForceShoot(false);
    shooter.measuredRpm = 900;
    healthy = false;
    headingReady = false;
    pitchDeg = 12;
    rollDeg = 0;
    robot.setScoringDistanceMeters(4.92);
    var nt = NetworkTableInstance.getDefault();
    var global = nt.getEntry(ShooterConfig.RPM_TRIM_KEY);
    var near = nt.getEntry(ShooterConfig.NEAR_RPM_TRIM_KEY);
    var far = nt.getEntry(ShooterConfig.FAR_RPM_TRIM_KEY);
    var offset = nt.getEntry(ShooterConfig.HOOD_OFFSET_KEY);
    global.setDouble(1);
    near.setDouble(1);
    far.setDouble(1);
    offset.setDouble(0);
    try {
      robot.holdForceShoot(true);
      tick();
      Thread.sleep(100);
      tick();
      assertEquals(RobotManagerState.PREPARE_FORCE_SCORE, robot.getState());
      assertEquals(1350 * ShooterConfig.DEFAULT_SCORE_RPM_TRIM + ShooterConfig.DEFAULT_SCORE_RPM_OFFSET, shooter.target * 60, 1e-9);
      assertEquals(12.5, hood.requestedAngle, 1e-9,
          "the existing real hood clamps this close-table endpoint to its 13-degree minimum");
      assertFalse(feeder.shooting);

      global.setDouble(1.1);
      near.setDouble(1.2);
      far.setDouble(0.7);
      offset.setDouble(2);
      robot.setScoringDistanceMeters(20);
      tick();
      assertEquals(1350 * 1.1 * 1.2 * ShooterConfig.DEFAULT_SCORE_RPM_TRIM + ShooterConfig.DEFAULT_SCORE_RPM_OFFSET, shooter.target * 60, 1e-9);
      assertEquals(14.5, hood.requestedAngle, 1e-9);
      robot.setScoringDistanceMeters(0.2);
      tick();
      assertEquals(1350 * 1.1 * 1.2 * ShooterConfig.DEFAULT_SCORE_RPM_TRIM + ShooterConfig.DEFAULT_SCORE_RPM_OFFSET, shooter.target * 60, 1e-9,
          "odometry range and far trim cannot change the operator's close shot");
      shooter.measuredRpm = shooter.target * 60;
      tick();
      assertEquals(RobotManagerState.FORCE_SCORE, robot.getState(), "manual aim bypasses pose and heading");
      assertTrue(feeder.shooting);
      shooter.measuredRpm += 262;
      tick();
      Thread.sleep(100);
      tick();
      assertEquals(RobotManagerState.PREPARE_FORCE_SCORE, robot.getState());
      assertFalse(feeder.shooting);
      shooter.measuredRpm = shooter.target * 60;
      tick();
      assertEquals(RobotManagerState.FORCE_SCORE, robot.getState(), "held force resumes when speed recovers");
      robot.holdForceShoot(false);
      tick();
      assertEquals(RobotManagerState.IDLE, robot.getState());
      assertFalse(feeder.shooting);
    } finally {
      robot.holdForceShoot(false);
      global.setDouble(1);
      near.setDouble(1);
      far.setDouble(1);
      offset.setDouble(0);
      shooter.measuredRpm = Double.NaN;
      healthy = true;
      headingReady = true;
      pitchDeg = 0;
      robot.setScoringDistanceMeters(2.79);
      tick();
    }
  }

  @Test
  void feedingOverspeedWindowIsSeparateFromLoadedDipAllowance() {
    for (var state : new RobotManagerState[] {RobotManagerState.FEED, RobotManagerState.FALLBACK_FEED}) {
      assertTrue(RobotManager.shooterSpeedInWindow(2450, 2300, state, false));
      assertFalse(RobotManager.shooterSpeedInWindow(2451, 2300, state, false));
      assertTrue(RobotManager.shooterSpeedInWindow(2000, 2300, state, false));
      assertFalse(RobotManager.shooterSpeedInWindow(1999, 2300, state, false));
    }
    assertTrue(RobotManager.shooterSpeedInWindow(2400, 2300, RobotManagerState.PREPARE_FEED, false));
    assertFalse(RobotManager.shooterSpeedInWindow(2401, 2300, RobotManagerState.PREPARE_FEED, false));
  }

  @Test
  void shuttleWaitsForSpeedAndPausesASustainedLoadedDipEvenWithCancellationOff() throws Exception {
    FeatureFlags.CANCEL_IN_PROGRESS_SHOT.getAsBoolean();
    var cancel = NetworkTableInstance.getDefault().getEntry("/FeatureFlags/CancelInProgressShot");
    cancel.setBoolean(false);
    robot.holdScore(false);
    robot.holdShuttle(false);
    healthy = true;
    headingReady = true;
    pitchDeg = 0;
    rollDeg = 0;
    robot.setFeedingDistanceMeters(8.71);
    shooter.measuredRpm = 1850.0;
    try {
      robot.holdShuttle(true);
      tick();
      Thread.sleep(100); // Expire any ready answer carried from a previous test/idle speed.
      tick();
      tick();
      assertEquals(2300.0, shooter.target * 60.0, 1e-9);
      assertEquals(RobotManagerState.PREPARE_FEED, robot.getState(),
          "the former 500 RPM gate could launch at 1850 toward a 2300 RPM target");
      assertEquals("SPIN-UP", robot.blockedBy());
      assertFalse(feeder.shooting);

      shooter.measuredRpm = 2300.0;
      tick();
      tick();
      assertEquals(RobotManagerState.FEED, robot.getState());
      assertTrue(feeder.shooting);
      shooter.measuredRpm = 2500.0; // Former symmetric 300 RPM window accepted this sustained error.
      tick();
      assertEquals(RobotManagerState.FEED, robot.getState(), "the existing brief-impact debounce is preserved");
      Thread.sleep(100);
      tick();
      assertEquals(RobotManagerState.PREPARE_FEED, robot.getState(),
          "sustained overspeed pauses the same held shuttle even with optional cancellation off");
      assertFalse(feeder.shooting);
      shooter.measuredRpm = 2300;
      tick();
      tick();
      assertEquals(RobotManagerState.FEED, robot.getState());
      shooter.measuredRpm = 1800.0;
      tick();
      assertEquals(RobotManagerState.FEED, robot.getState(), "brief ball impacts keep the volley moving");
      Thread.sleep(100);
      tick();
      assertEquals(RobotManagerState.PREPARE_FEED, robot.getState(),
          "sustained speed loss pauses transport despite optional cancellation being disabled");
      assertFalse(feeder.shooting);
      shooter.measuredRpm = 2050.0;
      tick();
      assertEquals(RobotManagerState.PREPARE_FEED, robot.getState(),
          "recovery must meet the tighter entry tolerance, not just the active tolerance");
      shooter.measuredRpm = 2300.0;
      tick();
      tick();
      assertEquals(RobotManagerState.FEED, robot.getState(), "held Y resumes without a fresh press");
      shooter.measuredRpm = 2050.0; // Inside the active 300 RPM tolerance, outside prepare's tighter one.
      healthy = false;
      tick();
      assertEquals(RobotManagerState.PREPARE_FALLBACK_FEED, robot.getState());
      assertFalse(feeder.shooting);
      healthy = true;
      tick(); // Reacquiring tracked aim always re-enters PREPARE, never borrows active readiness.
      assertEquals(RobotManagerState.PREPARE_FEED, robot.getState(),
          "cannot borrow the active-speed debounce to restart at an under-speed wheel");
      assertFalse(feeder.shooting);
      shooter.measuredRpm = 2300.0;
      tick();
      tick();
      assertEquals(RobotManagerState.FEED, robot.getState());
      robot.holdShuttle(false);
      tick();
      assertEquals(RobotManagerState.IDLE, robot.getState());
      assertFalse(feeder.shooting);
    } finally {
      shooter.measuredRpm = Double.NaN;
      cancel.setBoolean(true);
      robot.holdShuttle(false);
      tick();
    }
  }

  @Test
  void inclinationUsesBothAxesAndTheCandidateFiveDegreeCone() {
    assertEquals(0.0, RobotManager.inclinationDegrees(0.0, 0.0), 1e-9);
    assertEquals(5.0, RobotManager.inclinationDegrees(5.0, 0.0), 1e-9);
    assertTrue(RobotManager.inclinationDegrees(3.0, -3.0)
        < RobotManager.MAX_NORMAL_SHOT_INCLINATION_DEG);
    assertTrue(RobotManager.inclinationDegrees(4.0, 4.0)
        > RobotManager.MAX_NORMAL_SHOT_INCLINATION_DEG,
        "checking each axis independently would miss this combined inclination");
    assertTrue(Double.isNaN(RobotManager.inclinationDegrees(Double.NaN, 0.0)));
    assertTrue(Double.isNaN(RobotManager.inclinationDegrees(0.0, Double.POSITIVE_INFINITY)));
  }

  @Test
  void stationaryTiltStopsNormalShotsAndHeldRequestsResumeWhenLevelEvenWithoutOptionalCancellation() {
    FeatureFlags.CANCEL_IN_PROGRESS_SHOT.getAsBoolean();
    var cancel = NetworkTableInstance.getDefault().getEntry("/FeatureFlags/CancelInProgressShot");
    cancel.setBoolean(false);
    healthy = true;
    headingReady = true;
    try {
      for (boolean shuttle : new boolean[] {false, true}) {
        robot.holdScore(false);
        robot.holdShuttle(false);
        pitchDeg = 8.0;
        rollDeg = 0.0;
        if (shuttle) robot.holdShuttle(true);
        else robot.holdScore(true);
        RobotManagerState prepare = shuttle ? RobotManagerState.PREPARE_FEED : RobotManagerState.PREPARE_SCORE;
        RobotManagerState active = shuttle ? RobotManagerState.FEED : RobotManagerState.SCORE;
        // All other gates report ready, including zero motion and acceptable XY acceleration.
        for (double[] angles : new double[][] {{8, 0}, {-8, 0}, {0, 8}, {0, -8}, {4, 4},
            {Double.NaN, 0}, {0, Double.POSITIVE_INFINITY}}) {
          pitchDeg = angles[0];
          rollDeg = angles[1];
          tick();
          tick();
          assertEquals(prepare, robot.getState(), "stationary tilt cannot start a normal shot");
          assertEquals(Double.isFinite(angles[0]) && Double.isFinite(angles[1])
              ? "ROBOT TILTED" : "IMU NOT READY", robot.blockedBy());
          assertFalse(robot.chassisLevelForShot());
          assertFalse(feeder.shooting);
        }

        pitchDeg = 0.0;
        rollDeg = 0.0;
        tick();
        tick();
        assertEquals(active, robot.getState(), "held shot resumes when level without a new press");
        assertTrue(robot.chassisLevelForShot());
        assertEquals(0.0, robot.chassisInclinationDeg(), 1e-9);
        assertTrue(feeder.shooting);
        rollDeg = -8.0;
        tick();
        assertEquals(prepare, robot.getState(), "tilt stops active transport even with cancellation disabled");
        assertEquals("ROBOT TILTED", robot.blockedBy());
        assertFalse(feeder.shooting);
        rollDeg = 0.0;
        tick();
        tick();
        assertEquals(active, robot.getState());
        assertTrue(feeder.shooting);
        if (shuttle) robot.holdShuttle(false);
        else robot.holdScore(false);
        tick();
        assertEquals(RobotManagerState.IDLE, robot.getState());
        assertFalse(feeder.shooting);
      }

      pitchDeg = 8.0;
      robot.holdForceShoot(true);
      tick();
      tick();
      assertEquals(RobotManagerState.FORCE_SCORE, robot.getState(), "explicit held force shot remains the escape");
      assertTrue(feeder.shooting);
      robot.holdForceShoot(false);
      tick();
      assertEquals(RobotManagerState.IDLE, robot.getState());
      assertFalse(feeder.shooting);
    } finally {
      pitchDeg = 0.0;
      rollDeg = 0.0;
      cancel.setBoolean(true);
      robot.holdScore(false);
      robot.holdShuttle(false);
      robot.holdForceShoot(false);
    }
  }

  @Test
  void separateShotTrimsReachManagerTargetsOnceAndDoNotChangeIdle() {
    healthy = true;
    headingReady = true;
    var nt = NetworkTableInstance.getDefault();
    var global = nt.getEntry(ShooterConfig.RPM_TRIM_KEY);
    var near = nt.getEntry(ShooterConfig.NEAR_RPM_TRIM_KEY);
    var far = nt.getEntry(ShooterConfig.FAR_RPM_TRIM_KEY);
    var feed = nt.getEntry(ShooterConfig.FEED_RPM_TRIM_KEY);
    global.setDouble(1.1);
    near.setDouble(1.2);
    far.setDouble(0.9);
    feed.setDouble(1.3);
    try {
      robot.setScoringDistanceMeters(1.42);
      robot.holdScore(true);
      tick();
      assertEquals(1350.0 * 1.1 * 1.2 * ShooterConfig.DEFAULT_SCORE_RPM_TRIM + ShooterConfig.DEFAULT_SCORE_RPM_OFFSET, shooter.target * 60.0, 1e-9);
      robot.setScoringDistanceMeters(4.92);
      tick();
      assertEquals(1900.0 * 1.1 * 0.9 * ShooterConfig.DEFAULT_SCORE_RPM_TRIM + ShooterConfig.DEFAULT_SCORE_RPM_OFFSET, shooter.target * 60.0, 1e-9);
      robot.setScoringDistanceMeters(3.17);
      tick();
      assertEquals(ShooterConfig.DISTANCE_TO_SCORE_RPM.get(3.17) * 1.1 * 1.05 * ShooterConfig.DEFAULT_SCORE_RPM_TRIM + ShooterConfig.DEFAULT_SCORE_RPM_OFFSET,
          shooter.target * 60.0, 1e-9, "near/far corrections interpolate at the midpoint");
      robot.holdScore(false);
      tick();
      assertEquals(250.0, shooter.target * 60.0, 1e-9, "shot trims do not alter warm idle");
      robot.setFeedingDistanceMeters(8.71);
      robot.holdShuttle(true);
      tick();
      assertEquals(2300.0 * 1.1 * 1.3, shooter.target * 60.0, 1e-9,
          "shuttle uses its own trim and the global trim exactly once");
      near.setDouble(1.4);
      far.setDouble(0.7);
      tick();
      assertEquals(2300.0 * 1.1 * 1.3, shooter.target * 60.0, 1e-9,
          "scoring corrections cannot change shuttle speed");
      feed.setDouble(20.0);
      tick();
      assertEquals(2300.0 * 1.1 * 1.6, shooter.target * 60.0, 1e-9);
      feed.setDouble(Double.NaN);
      tick();
      assertEquals(2300.0 * 1.1, shooter.target * 60.0, 1e-9);
    } finally {
      robot.holdScore(false);
      robot.holdShuttle(false);
      global.setDouble(1.0);
      near.setDouble(1.0);
      far.setDouble(1.0);
      feed.setDouble(1.0);
      robot.setScoringDistanceMeters(2.79);
    }
  }

  @Test
  void hubScoreWaitsResumesAndStopsOnPoseLossWithoutOptionalCancellation() {
    resetHeldTest();
    FeatureFlags.CANCEL_IN_PROGRESS_SHOT.getAsBoolean();
    var cancel = NetworkTableInstance.getDefault().getEntry("/FeatureFlags/CancelInProgressShot");
    cancel.setBoolean(false);
    try {
      healthy = headingReady = false;
      robot.holdScore(true); tick();
      assertEquals(RobotManagerState.PREPARE_SCORE, robot.getState());
      assertEquals("POSE LOST", robot.blockedBy());
      assertFalse(feeder.shooting);
      healthy = headingReady = true; tick(); tick();
      assertEquals(RobotManagerState.SCORE, robot.getState());
      assertTrue(feeder.shooting);
      healthy = headingReady = false; tick();
      assertEquals(RobotManagerState.PREPARE_SCORE, robot.getState());
      assertFalse(feeder.shooting);
      healthy = headingReady = true; tick(); tick();
      assertEquals(RobotManagerState.SCORE, robot.getState());
      robot.holdScore(false); tick();
      assertEquals(RobotManagerState.IDLE, robot.getState());
      assertFalse(feeder.shooting);
      healthy = headingReady = false;
      controlledHub.matchSeconds = 45; // Known inactive shift: explicit close force remains available.
      robot.holdForceShoot(true); tick(); tick();
      assertEquals(RobotManagerState.FORCE_SCORE, robot.getState());
      assertTrue(feeder.shooting);
      robot.holdForceShoot(false); tick();
      assertEquals(RobotManagerState.IDLE, robot.getState());
      assertFalse(feeder.shooting);
    } finally {
      cancel.setBoolean(true); resetHeldTest();
    }
  }

  @Test
  void heldYUsesLiveRangeThenFixedManualFallbackAndReacquiresAimBeforeFeeding() {
    resetHeldTest();
    manualSpeedMps = manualTurnRateRadps = 0;
    try {
      robot.setFeedingDistanceMeters(6.0);
      robot.holdShuttle(true); tick(); tick();
      assertEquals(RobotManagerState.FEED, robot.getState());
      assertEquals(ShooterConfig.feedingRpm(6), shooter.target * 60, 1e-9);
      assertEquals(frc.robot.hood.HoodConfig.DISTANCE_TO_FEED_DEG.get(6), hood.requestedAngle, 1e-9);
      healthy = headingReady = false;
      robot.setFeedingDistanceMeters(Double.NaN);
      manualSpeedMps = .5; tick(); tick();
      assertEquals(RobotManagerState.PREPARE_FALLBACK_FEED, robot.getState());
      assertEquals("STOP TO SHUTTLE", robot.blockedBy());
      assertFalse(feeder.shooting);
      assertEquals(ShooterConfig.feedingRpm(8.71), shooter.target * 60, 1e-9);
      assertEquals(frc.robot.hood.HoodConfig.DISTANCE_TO_FEED_DEG.get(8.71), hood.requestedAngle, 1e-9);
      manualSpeedMps = 0; tick(); tick();
      assertEquals(RobotManagerState.FALLBACK_FEED, robot.getState());
      assertTrue(feeder.shooting, "held Y permits stationary manual aim when pose/range is unavailable");
      robot.holdManualShuttle(false); tick();
      assertEquals(RobotManagerState.FALLBACK_FEED, robot.getState(), "the chord poll cannot cancel held Y");
      manualTurnRateRadps = .36; tick();
      assertEquals("STOP TO SHUTTLE", robot.blockedBy());
      assertFalse(feeder.shooting);
      manualTurnRateRadps = 0; tick(); tick();
      assertTrue(feeder.shooting);
      healthy = true;
      robot.setFeedingDistanceMeters(7.355); tick();
      assertEquals(RobotManagerState.PREPARE_FEED, robot.getState());
      assertFalse(feeder.shooting, "new live range and target must reacquire readiness before feed");
      tick();
      assertEquals("HEADING", robot.blockedBy());
      assertFalse(feeder.shooting);
      headingReady = true; tick(); tick();
      assertEquals(RobotManagerState.FEED, robot.getState());
      assertEquals(ShooterConfig.feedingRpm(7.355), shooter.target * 60, 1e-9);
      robot.holdShuttle(false); tick();
      assertEquals(RobotManagerState.IDLE, robot.getState());
      assertFalse(feeder.shooting);
    } finally {
      manualSpeedMps = manualTurnRateRadps = Double.NaN; resetHeldTest();
    }
  }

  @Test
  void cachedZeroMotionCannotAuthorizeYFallbackAfterItsNativeFrameExpires() {
    resetHeldTest();
    healthy = false;
    robot.setFeedingDistanceMeters(Double.NaN);
    double[] age = {0};
    robot.setMeasuredChassisSpeedMps(() -> frc.robot.drive.ShuttleMotion.observe(true, age[0], 0, 0, 0).speedMps());
    robot.setMeasuredChassisTurnRateRadps(() -> frc.robot.drive.ShuttleMotion.observe(true, age[0], 0, 0, 0).turnRateRadps());
    try {
      robot.holdShuttle(true); tick(); tick();
      assertEquals(RobotManagerState.FALLBACK_FEED, robot.getState());
      assertTrue(feeder.shooting);
      age[0] = .101; tick();
      assertEquals(RobotManagerState.PREPARE_FALLBACK_FEED, robot.getState());
      assertEquals("DRIVE SPEED UNKNOWN", robot.blockedBy());
      assertFalse(feeder.shooting, "cached zeros cannot keep a fallback shot running");
      age[0] = 0; tick(); tick();
      assertTrue(feeder.shooting, "fresh stationary motion permits the held fallback again");
      robot.holdShuttle(false); tick();
      assertFalse(feeder.shooting);
    } finally {
      robot.setMeasuredChassisSpeedMps(() -> manualSpeedMps);
      robot.setMeasuredChassisTurnRateRadps(() -> manualTurnRateRadps);
      resetHeldTest();
    }
  }

  @Test
  void ordinaryAutoFeedCannotUseBlindPresetWhenRangeIsInvalidEvenWithoutCancellation() throws Exception {
    resetHeldTest();
    FeatureFlags.CANCEL_IN_PROGRESS_SHOT.getAsBoolean();
    var cancel = NetworkTableInstance.getDefault().getEntry("/FeatureFlags/CancelInProgressShot");
    cancel.setBoolean(false);
    try {
      DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
      DriverStationSim.notifyNewData(); Thread.sleep(100);
      inAllianceZone = false;
      robot.setFeedingDistanceMeters(8.71);
      robot.prepareFeedRequest(); tick(); tick();
      assertEquals(RobotManagerState.FEED, robot.getState());
      assertTrue(feeder.shooting);
      for (double invalid : new double[] {Double.NaN, Double.POSITIVE_INFINITY, 0, -1}) {
        robot.setFeedingDistanceMeters(invalid); tick(); tick();
        assertEquals(RobotManagerState.PREPARE_FEED, robot.getState());
        assertEquals("FEED RANGE UNKNOWN", robot.blockedBy());
        assertFalse(feeder.shooting, "auto never borrows Y's manual fallback permission");
        robot.setFeedingDistanceMeters(8.71); tick(); tick();
        assertEquals(RobotManagerState.FEED, robot.getState());
      }
    } finally {
      robot.idleRequest(); cancel.setBoolean(true);
      DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
      DriverStationSim.notifyNewData(); Thread.sleep(100); resetHeldTest();
    }
  }

  @Test
  void unavailableRangeUsesPresetEvenWithHealthyPoseAndCannotLatchIntoAuto() throws Exception {
    resetHeldTest();
    manualSpeedMps = manualTurnRateRadps = 0;
    try {
      for (double invalid : new double[] {Double.NaN, Double.POSITIVE_INFINITY, 0, -1}) {
        robot.setFeedingDistanceMeters(invalid);
        robot.holdShuttle(true); tick(); tick();
        assertEquals(RobotManagerState.FALLBACK_FEED, robot.getState());
        assertEquals(ShooterConfig.feedingRpm(8.71), shooter.target * 60, 1e-9);
        assertTrue(Double.isFinite(hood.requestedAngle));
        robot.holdShuttle(false); tick();
        assertEquals(RobotManagerState.IDLE, robot.getState());
        assertFalse(feeder.shooting);
      }
      robot.holdShuttle(true); tick(); tick();
      DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
      DriverStationSim.notifyNewData(); Thread.sleep(100); tick();
      assertEquals(RobotManagerState.IDLE, robot.getState());
      assertFalse(feeder.shooting, "teleop fallback cannot carry into autonomous");
      robot.setFeedingDistanceMeters(Double.NaN);
      robot.prepareFeedRequest(); tick();
      assertEquals(RobotManagerState.PREPARE_FEED, robot.getState(), "auto never chooses the blind Y fallback");
      assertFalse(feeder.shooting);
    } finally {
      DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
      DriverStationSim.notifyNewData(); Thread.sleep(100);
      manualSpeedMps = manualTurnRateRadps = Double.NaN; resetHeldTest();
    }
  }

}
