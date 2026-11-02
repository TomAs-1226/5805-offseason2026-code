package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.Constants.CanDevice;
import java.util.List;
import org.junit.jupiter.api.Test;

/** What the Find motor mode concludes from one run, and what it refuses to run at all. */
class MotorFinderTest {

  private static final String[] MODULES = NumbersDrivetrain.MODULE_NAMES;
  private static final double[] NOTHING = {0, 0, 0, 0};

  private static CanDevice plan(String name) {
    return Constants.canPlan().stream().filter(d -> d.name().equals(name)).findFirst().orElseThrow();
  }

  @Test
  void aSteerMotorIsNamedByTheCanCoderThatMoved() {
    CanDevice fl = plan("FrontLeftSteer");
    String v = MotorFinder.verdict(fl.id(), fl, fl.bus(), true, 12.1, new double[] {37.5, 0.4, -1.0, 0}, MODULES);
    assertTrue(v.contains("FrontLeft module") && v.contains("STEER") && v.endsWith("matches the plan."), v);

    // The plan says front-left, the back-right CANcoder moved: the ids are crossed.
    String crossed = MotorFinder.verdict(fl.id(), fl, fl.bus(), true, 12.1, new double[] {0, 0, 0, -40}, MODULES);
    assertTrue(crossed.contains("BackRight module") && crossed.contains("MISMATCH"), crossed);
  }

  @Test
  void aDriveMotorMovesNoCanCoder() {
    CanDevice br = plan("BackRightDrive");
    String v = MotorFinder.verdict(br.id(), br, br.bus(), true, 8.0, NOTHING, MODULES);
    assertTrue(v.contains("a drive motor") && v.contains("BackRight wheel"), v);
    // ...and a planned steer that moves no CANcoder is a mismatch, not a drive motor.
    CanDevice fr = plan("FrontRightSteer");
    assertTrue(MotorFinder.verdict(fr.id(), fr, fr.bus(), true, 8.0, NOTHING, MODULES).contains("MISMATCH"));
  }

  @Test
  void aMechanismMotorIsCheckedAgainstWhatPositiveShouldDo() {
    CanDevice intake = plan("IntakeLeft");
    String v = MotorFinder.verdict(intake.id(), intake, intake.bus(), true, 9.0, NOTHING, MODULES);
    assertTrue(v.contains("the intake rollers pull fuel in"), v);
    assertTrue(v.contains("inversion"), v);
  }

  @Test
  void theRepairedIntakeRestoresLeftLeaderAndRightFollowerMetadata() {
    CanDevice left = plan("IntakeLeft");
    assertNull(MotorFinder.refusal(left.id(), left));
    assertNull(MotorFinder.refusal(31, plan("IntakeRight")));
    assertEquals("IntakeLeft", plan("IntakeRight").leader());
  }

  @Test
  void aFollowerRunAloneIsReportedAsNoLongerFollowing() {
    CanDevice follower = plan("ShooterTopLeft");
    String v = MotorFinder.verdict(follower.id(), follower, follower.bus(), true, 9.0, NOTHING, MODULES);
    assertTrue(v.contains("follower of ShooterTopRight") && v.contains("restart the robot code"), v);
  }

  @Test
  void silenceAndStillnessAreToldApart() {
    CanDevice hood = plan("Hood");
    assertTrue(MotorFinder.verdict(hood.id(), hood, hood.bus(), false, 0, NOTHING, MODULES).contains("did not answer"));
    assertTrue(MotorFinder.verdict(hood.id(), hood, hood.bus(), true, 0.01, NOTHING, MODULES).contains("did not turn"));
    assertTrue(MotorFinder.verdict(44, null, Constants.SHOOTER_BUS, true, 3.0, NOTHING, MODULES)
        .contains("not in the CAN plan"));
  }

  @Test
  void theDeploySensorsAndNonsenseAreRefused() {
    for (String deploy : List.of("DeployLeader", "DeployFollower")) {
      CanDevice d = plan(deploy);
      String r = MotorFinder.refusal(d.id(), MotorFinder.planned(d.id(), Constants.canPlan()));
      assertTrue(r != null && r.contains("racks"), deploy + ": " + r);
    }
    CanDevice encoder = plan("FrontLeftEncoder");
    // An id shared by a Talon and a sensor on different buses resolves to the Talon; the encoder's own
    // id here is unique, so it resolves to the encoder and is refused as not a motor.
    CanDevice resolved = MotorFinder.planned(encoder.id(), Constants.canPlan());
    assertEquals("FrontLeftEncoder", resolved.name());
    assertTrue(MotorFinder.refusal(encoder.id(), resolved).contains("not a motor"));
    assertTrue(MotorFinder.refusal(63, null).contains("not a CAN id"));
    assertNull(MotorFinder.refusal(44, null), "an id the plan does not have is still worth finding");
    assertNull(MotorFinder.refusal(plan("Hood").id(), plan("Hood")));
  }
}
