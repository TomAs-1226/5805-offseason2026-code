package frc.robot.localization;

import static org.junit.jupiter.api.Assertions.*;
import frc.lib.catalyst.subsystems.vision.*;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.system.Timer;

/** Feasibility of the existing fusion plumbing, not LL4 hardware or an implemented ARES navigator. */
class ThreeCameraVisionFeasibilityTest {
  @org.junit.jupiter.api.BeforeAll static void stableCaptureClock() {
    assertTrue(org.wpilib.hardware.hal.HAL.initialize());
    org.wpilib.simulation.SimHooks.pauseTiming();
    org.wpilib.simulation.SimHooks.stepTimingAsync(2);
  }
  @org.junit.jupiter.api.AfterAll static void restoreClock() {
    org.wpilib.simulation.SimHooks.resumeTiming();
    org.wpilib.hardware.hal.HAL.shutdown();
  }
  private static final Pose2d HERE = new Pose2d(3, 2, Rotation2d.ZERO);
  private record Frame(String name, double x, double capture, boolean connected) implements CameraSource {
    @Override public String getName() { return name; }
    @Override public boolean isConnected() { return connected; }
    @Override public Optional<PoseEstimate> getEstimatedPose() {
      return connected ? Optional.of(new PoseEstimate(new Pose2d(x, 2, Rotation2d.ZERO), capture, 2, 2, 0))
          : Optional.empty();
    }
  }
  private static final class Sink implements VisionPoseSink {
    final List<Double> fused = new ArrayList<>();
    final List<Double> times = new ArrayList<>();
    @Override public Pose2d getPose() { return HERE; }
    @Override public ChassisVelocities getChassisSpeeds() { return new ChassisVelocities(); }
    @Override public void addVisionMeasurement(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs) {
      fused.add(pose.getX()); times.add(timestamp);
    }
    @Override public void resetPose(Pose2d pose, double timestamp) { fail("no navigation reset requested"); }
  }
  private static VisionSubsystem vision(Sink sink, List<Frame> frames) {
    var builder = VisionConfig.builder().poseSink(sink).seedFromVision(false).maxLatency(.20);
    frames.forEach(builder::addCamera);
    return new VisionSubsystem(builder.build());
  }

  @Test void threeFreshCamerasFuseInCaptureOrderRegardlessOfRegistrationOrder() {
    double now = Timer.getTimestamp();
    var frames = List.of(new Frame("ares-rear", 3.01, now - .03, true),
        new Frame("ares-front", 3.02, now - .02, true), new Frame("ares-third", 3.03, now - .01, true));
    for (var order : List.of(List.of(0,1,2),List.of(0,2,1),List.of(1,0,2),
        List.of(1,2,0),List.of(2,0,1),List.of(2,1,0))) {
      var sink = new Sink();
      var v = vision(sink, order.stream().map(frames::get).toList());
      v.periodic();
      assertEquals(3, v.getTotalAccepted());
      assertEquals(List.of(3.01, 3.02, 3.03), sink.fused);
      assertEquals(List.of(now - .03, now - .02, now - .01), sink.times);
    }
  }

  @Test void staleThirdCameraIsRejectedWhileFreshSourcesKeepFusing() {
    double now = Timer.getTimestamp();
    var sink = new Sink();
    var v = vision(sink, List.of(new Frame("ares-rear",3.01,now-.02,true),
        new Frame("ares-front",3.02,now-.01,true),new Frame("ares-third",3.03,now-1,true)));
    v.periodic();
    assertEquals(2, v.getTotalAccepted());
    assertEquals(1, v.getTotalRejected());
    assertEquals(List.of(3.01,3.02),sink.fused);
  }

  @Test void disconnectingTheThirdCameraCannotRemoveTheRemainingPoseSources() {
    double now = Timer.getTimestamp();
    var sink = new Sink();
    var v = vision(sink, List.of(new Frame("ares-rear",3.01,now-.02,true),
        new Frame("ares-front",3.02,now-.01,true),new Frame("ares-third",3.03,now-.01,false)));
    v.periodic();
    assertEquals(2,v.getTotalAccepted());
    assertEquals(List.of(3.01,3.02),sink.fused);
    assertEquals(3,v.health().reports().size(),"offline camera remains diagnosed, not silently removed");
  }
}
