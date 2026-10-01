package frc.robot.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.catalyst.autonomy.SharedControl;
import frc.lib.catalyst.autonomy.VelocityLimiter;
import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.Test;

/**
 * A real driver's session, replayed through the shared control on a laptop: 8.2 minutes of a new
 * driver on Catalyst X1, 50 Hz ({@code driver/x1-new-driver-2026-09-29.csv}). It is one driver on one
 * robot, used as an input a person actually produced - not as tuning for Numbers.
 *
 * <p>Two questions. Does the acceleration limit hold however the stick is thrown, without ever asking
 * for more speed than the driver did? And would the heading hold have kept the heading that, in the
 * recording, wandered while the driver's turn stick was at rest?
 */
class DriverReplayTest {

  private record Sample(double t, double fwd, double left, double turn, double headingDeg) {}

  /** Numbers' top speed, about; the recording's sticks are -1..1. */
  private static final double TOP_SPEED_MPS = 4.0;

  private static List<Sample> recording() throws Exception {
    List<Sample> samples = new ArrayList<>();
    try (var in = DriverReplayTest.class.getResourceAsStream("/driver/x1-new-driver-2026-09-29.csv");
        var reader = new BufferedReader(new InputStreamReader(in, StandardCharsets.UTF_8))) {
      String line;
      while ((line = reader.readLine()) != null) {
        if (line.startsWith("#") || line.startsWith("t,")) {
          continue;
        }
        String[] c = line.split(",");
        samples.add(new Sample(Double.parseDouble(c[0]), Double.parseDouble(c[1]), Double.parseDouble(c[2]),
            Double.parseDouble(c[3]), Double.parseDouble(c[4])));
      }
    }
    return samples;
  }

  @Test
  void theAccelerationLimitHoldsThroughEveryThrowOfTheStick() throws Exception {
    List<Sample> samples = recording();
    assertTrue(samples.size() > 20000, "the whole session is there: " + samples.size());

    DriverPreset preset = DriverPreset.NEUTRAL;
    VelocityLimiter limiter = new VelocityLimiter();
    double worstAsked = 0.0;
    double worstSent = 0.0;
    double lagSum = 0.0;
    int lagCount = 0;
    double[] last = {0.0, 0.0};
    double lastAskedX = 0.0;
    double lastAskedY = 0.0;
    for (Sample s : samples) {
      double askX = s.fwd() * TOP_SPEED_MPS;
      double askY = s.left() * TOP_SPEED_MPS;
      double[] sent = limiter.limit(0.02, askX, askY, preset.accelMpsSq, preset.decelMpsSq);
      worstAsked = Math.max(worstAsked, Math.hypot(askX - lastAskedX, askY - lastAskedY) / 0.02);
      worstSent = Math.max(worstSent, Math.hypot(sent[0] - last[0], sent[1] - last[1]) / 0.02);
      // Never faster than both what is asked now and what it was already doing.
      assertTrue(Math.hypot(sent[0], sent[1])
              <= Math.max(Math.hypot(askX, askY), Math.hypot(last[0], last[1])) + 1e-9,
          "the limiter never adds speed");
      lagSum += Math.hypot(askX - sent[0], askY - sent[1]);
      lagCount++;
      last = sent;
      lastAskedX = askX;
      lastAskedY = askY;
    }
    System.out.printf("[replay] stick asked up to %.0f m/s^2; the limiter sent at most %.1f; mean gap %.2f m/s%n",
        worstAsked, worstSent, lagSum / lagCount);
    assertTrue(worstAsked > 100.0, "this driver throws the stick: the raw command steps by " + worstAsked + " m/s^2");
    assertEquals(preset.decelMpsSq, worstSent, 1e-6, "the limiter never sends more than its harder limit");
    assertTrue(lagSum / lagCount < 0.6, "and on average the robot is within 0.6 m/s of what was asked");
  }

  @Test
  void theHoldKeepsTheHeadingThatWanderedInTheRecording() throws Exception {
    List<Sample> samples = recording();
    DriverPreset preset = DriverPreset.NEUTRAL;
    SharedControl shared = new SharedControl(new SharedControl.Config());

    // The simulated heading: the hold's own turn, plus whatever turned the real robot while the
    // driver's turn stick was at rest (the recorded heading's change), taken as a disturbance. While
    // the driver turns, the heading follows the recording.
    double heading = Math.toRadians(samples.get(0).headingDeg());
    List<Double> recordedWander = new ArrayList<>();
    List<Double> heldWander = new ArrayList<>();
    double stretchStartRecorded = Double.NaN;
    double stretchStartHeld = Double.NaN;
    int stretchLoops = 0;
    double yawRate = 0.0;

    for (int i = 1; i < samples.size(); i++) {
      Sample s = samples.get(i);
      Sample before = samples.get(i - 1);
      double recordedRate = Math.toRadians(s.headingDeg() - before.headingDeg()) / 0.02;
      boolean turning = Math.abs(s.turn()) > 0.0;
      boolean translating = Math.hypot(s.fwd(), s.left()) > 0.0;

      List<SharedControl.HeadingProposal> headings = translating
          ? List.of(SharedControl.HeadingProposal.hold("HOLD", preset.holdKp, 2.5, "holding"))
          : List.of();
      SharedControl.Decision d = shared.decide(s.t(),
          new SharedControl.Driver(s.fwd() * TOP_SPEED_MPS, s.left() * TOP_SPEED_MPS, recordedRate, turning),
          heading, yawRate, headings, Optional.empty());

      if (turning) {
        yawRate = recordedRate;
      } else {
        yawRate = recordedRate + d.omega();
      }
      heading += yawRate * 0.02;

      // A stretch: translating, turn stick at rest, the hold owning the heading.
      boolean held = d.headingOwner().equals("HOLD");
      if (held) {
        if (stretchLoops == 0) {
          stretchStartRecorded = s.headingDeg();
          stretchStartHeld = Math.toDegrees(heading);
        }
        stretchLoops++;
      }
      if (!held || i == samples.size() - 1) {
        if (stretchLoops > 25) {
          recordedWander.add(Math.abs(before.headingDeg() - stretchStartRecorded));
          heldWander.add(Math.abs(Math.toDegrees(heading - yawRate * 0.02) - stretchStartHeld));
        }
        stretchLoops = 0;
      }
    }

    Collections.sort(recordedWander);
    Collections.sort(heldWander);
    double recordedMedian = recordedWander.get(recordedWander.size() / 2);
    double recordedWorst = recordedWander.get(recordedWander.size() - 1);
    double heldMedian = heldWander.get(heldWander.size() / 2);
    double heldWorst = heldWander.get(heldWander.size() - 1);
    System.out.printf("[replay] %d stretches; heading wandered %.1f deg (median) / %.1f (worst) in the recording; "
        + "held: %.2f / %.2f%n", recordedWander.size(), recordedMedian, recordedWorst, heldMedian, heldWorst);

    assertTrue(recordedWander.size() > 40, "enough stretches to judge: " + recordedWander.size());
    assertTrue(recordedMedian > 2.0, "the recording's heading did wander: " + recordedMedian);
    assertTrue(heldMedian < 1.0, "held, a typical stretch stays within a degree: " + heldMedian);
    assertTrue(heldWorst < recordedWorst / 3.0, "and the worst is a third of the recording's or less: " + heldWorst);
  }
}
