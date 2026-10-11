package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.hardware.TalonFX;
import frc.lib.catalyst.hardware.CANRegistry;
import frc.robot.deploy.Deploy;
import frc.robot.hood.Hood;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;

/**
 * The intake and the hood without a drive into a stop: the zero the robot is switched on with, the
 * travel a person measures by hand, and what happens when either is missing or wrong. In simulation,
 * where "moving the mechanism by hand" is writing the two motor controllers' counts.
 *
 * <p>The stall cut-out's own logic is in {@code TravelGuardTest}; simulation's motors draw no
 * current, so it cannot be tripped here.
 */
class TravelSimTest {

  /** 581's scale, motor rotations per inch: what an unmeasured deploy reports in. */
  private static final double NOMINAL_ROT_PER_IN = 5.0 / Math.PI;

  private static void tick(Deploy deploy) throws InterruptedException {
    deploy.periodic();
    Thread.sleep(20);
  }

  /** A few loops: a command is sent in one loop and the encoders are read at the start of the next. */
  private static void settle(Deploy deploy) throws InterruptedException {
    for (int i = 0; i < 3; i++) {
      tick(deploy);
    }
  }

  /** Put the carriage where a hand would: both sides' counts, in the deploy's current inches. */
  private static void slide(Deploy deploy, double inches) throws InterruptedException {
    TalonFX leader = deploy.getMechanism().getDifferentialMechanism().getLeader();
    TalonFX follower = deploy.getMechanism().getDifferentialMechanism().getFollower();
    leader.setPosition(inches);
    follower.setPosition(inches);
    // A hand moves both sides at once; the simulated encoders show a written count a moment apart,
    // and a moment late - long enough to matter to a deploy whose first reading decides its zero.
    Thread.sleep(150);
    for (int i = 0; i < 3; i++) {
      tick(deploy);
    }
  }

  /** Ask for an angle and give the simulated encoder a moment to show it. */
  private static void ask(Hood hood, double degrees) throws InterruptedException {
    hood.setAngleDeg(degrees);
    Thread.sleep(40);
    hood.setAngleDeg(degrees);
    Thread.sleep(20);
  }

  private static void turn(Hood hood, double degrees) throws InterruptedException {
    hood.getMechanism().getMotor().getTalonFX().setPosition(degrees / 360.0);
    Thread.sleep(40);
    hood.idle();
    Thread.sleep(20);
    hood.idle();
  }

  @Test
  void theIntakeAndTheHoodTakeTheirZeroAndTheirTravelWithoutADrive() throws Exception {
    assert HAL.initialize();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    Thread.sleep(100);

    // ================= the intake =================

    // ---- Unmeasured: it takes no zero and does not move.
    Deploy deploy = new Deploy(Deploy.NOMINAL_TRAVEL_MOTOR_ROTATIONS, false);
    settle(deploy);
    double rest = Deploy.MIN_LENGTH_INCHES - 0.15;
    assertEquals(rest, deploy.getLengthInches(), 0.05, "switched on, it is taken as resting on its inner end");
    deploy.home();
    settle(deploy);
    assertFalse(deploy.isCalibrated());
    assertFalse(deploy.hasHomed(), "an intake whose travel nobody measured refuses a zero");
    deploy.setLengthInches(Deploy.MAX_LENGTH_INCHES);
    settle(deploy);
    assertEquals(rest, deploy.getLengthInches(), 0.05, "and has not moved");

    // ---- The hand travel: pushed in to one end, pulled out to the other, left part-way.
    // This rack's real travel is 9.0 motor rotations (18 teeth), shorter than 581's 11.3.
    double travelRot = 9.0;
    double inEnd = -0.2;                               // where the count happened to be at the inner end
    double outEnd = inEnd + travelRot / NOMINAL_ROT_PER_IN;
    slide(deploy, 0.3);
    deploy.beginHandTravel(false);
    assertTrue(deploy.measuringHandTravel());
    slide(deploy, inEnd);
    slide(deploy, outEnd);
    slide(deploy, 3.0);
    slide(deploy, outEnd - 0.1);
    double leftAt = 2.0;
    slide(deploy, leftAt);
    deploy.setLengthInches(Deploy.MAX_LENGTH_INCHES);
    tick(deploy);
    assertEquals(leftAt, deploy.getLengthInches(), 0.05, "while it is measured nothing drives it");

    Deploy.HandResult found = deploy.endHandTravel();
    System.out.println("[travel] " + found.message());
    assertTrue(found.ok(), found.message());
    assertEquals(travelRot, found.travelMotorRotations(), 0.05);
    assertTrue(deploy.isCalibrated());
    assertTrue(deploy.hasHomed(), "the measurement is also the zero: nothing had to be stowed first");
    assertEquals("MEASURED", deploy.zeroFrom());
    // It was left 2.2 nominal inches from the inner end: 3.50 of the 9.0 rotations, 39% of the way.
    double share = (leftAt - inEnd) * NOMINAL_ROT_PER_IN / travelRot;
    // The lengths cover EXTEND_SHARE of the travel; the rest is kept clear at the outer stop.
    double span = ((Deploy.MAX_LENGTH_INCHES + 0.15) - (Deploy.MIN_LENGTH_INCHES - 0.15)) / Deploy.EXTEND_SHARE;
    assertEquals(Deploy.MIN_LENGTH_INCHES - 0.15 + share * span, deploy.getLengthInches(), 0.05,
        "the code's lengths are laid over the measured travel");

    // ---- With a zero it does what the hopper asks, inside the range.
    settle(deploy);
    assertEquals(Deploy.DEPLOYED_LENGTH_INCHES, deploy.getLengthInches(), 0.05, "a fresh zero ends at full extension");
    assertEquals(Deploy.MAX_OPERATIONAL_LENGTH_INCHES, deploy.getMechanism().clamp(99), 1e-9,
        "the operational clamp admits optional reach without changing measured travel scaling");
    assertTrue(deploy.isFullyExtended());
    deploy.setLengthInches(0.0);
    settle(deploy);
    assertEquals(Deploy.STOW_LENGTH_INCHES, deploy.getLengthInches(), 0.05, "powered stow stays clear of the bumpers");
    assertTrue(deploy.isFullyStowed());
    deploy.setLengthInchesMotionMagic(0.0);
    settle(deploy);
    assertEquals(Deploy.STOW_LENGTH_INCHES, deploy.getLengthInches(), 0.05, "profiled moves use the same clearance floor");
    deploy.setLengthInches(99.0);
    settle(deploy);
    assertEquals(Deploy.MAX_OPERATIONAL_LENGTH_INCHES, deploy.getLengthInches(), 0.05,
        "an unlimited request stops at optional reach, never past the operational range");

    // ---- A hand travel that is not one changes nothing: the zero and the scale it had stand.
    deploy.beginHandTravel(false);
    slide(deploy, 11.8);
    slide(deploy, 11.0);
    Deploy.HandResult nudge = deploy.endHandTravel();
    assertFalse(nudge.ok(), "0.8 in is not end to end: " + nudge.message());
    assertTrue(deploy.hasHomed(), "and the zero it had is kept");
    assertTrue(deploy.isCalibrated());

    // ---- A person's word that it is stowed.
    deploy.markStowedHere();
    assertEquals("MARKED STOWED", deploy.zeroFrom());
    assertEquals(Deploy.MIN_LENGTH_INCHES - 0.15, deploy.getLengthInches(), 0.01, "resting on the inner end");

    // ---- Switched on stowed: a motor controller counting from about zero is on its inner end.
    CANRegistry.clear();
    Deploy fresh = new Deploy();
    slide(fresh, 0.4);
    assertEquals("ASSUMED STOWED", fresh.zeroFrom());
    assertEquals(rest, fresh.getLengthInches(), 0.01, "at start-up, before anything is asked");
    assertFalse(fresh.hasHomed(), "and it acts on it only once it is asked for its zero");
    fresh.home();
    settle(fresh);
    assertTrue(fresh.hasHomed());
    assertEquals(Deploy.DEPLOYED_LENGTH_INCHES, fresh.getLengthInches(), 0.05, "a fresh zero ends at full extension");

    // ---- Pulled out by hand between power-on and the match. The count was set at start-up, so it has
    // followed the carriage: it is known to be 6 in out, not mistaken for a count that was kept.
    CANRegistry.clear();
    Deploy pulled = new Deploy();
    slide(pulled, 0.3);
    assertEquals("ASSUMED STOWED", pulled.zeroFrom());
    slide(pulled, rest + 6.0);
    assertEquals(rest + 6.0, pulled.getLengthInches(), 0.05);
    assertEquals("ASSUMED STOWED", pulled.zeroFrom(), "the start-up rule ran once, at start-up");

    // ---- The robot code restarted with the intake out: the count it kept stands. Assuming "stowed"
    // here is what would drive it a whole travel past the outer end.
    CANRegistry.clear();
    Deploy restarted = new Deploy();
    slide(restarted, 9.0);
    assertEquals("COUNT KEPT", restarted.zeroFrom());
    assertEquals(9.0, restarted.getLengthInches(), 0.05, "it is where it was");
    restarted.home();
    settle(restarted);
    assertTrue(restarted.hasHomed());
    // The two sides disagreeing by more than an inch is not a count worth keeping.
    CANRegistry.clear();
    Deploy racked = new Deploy();
    racked.getMechanism().getDifferentialMechanism().getLeader().setPosition(11.8);
    racked.getMechanism().getDifferentialMechanism().getFollower().setPosition(7.0);
    Thread.sleep(150);
    settle(racked);
    assertEquals("ASSUMED STOWED", racked.zeroFrom());

    // ---- The hand travel also says whether the motors are the right way round. Begun stowed, a count
    // that falls as the intake comes out belongs to motors that would extend it by driving inward.
    CANRegistry.clear();
    Deploy backwards = new Deploy(Deploy.NOMINAL_TRAVEL_MOTOR_ROTATIONS, false);
    settle(backwards);
    backwards.beginHandTravel(true);
    slide(backwards, rest);
    slide(backwards, rest - 6.0);
    slide(backwards, rest - 3.0);
    Deploy.HandResult wrongWay = backwards.endHandTravel();
    System.out.println("[travel] " + wrongWay.message());
    assertFalse(wrongWay.ok());
    assertTrue(wrongWay.message().contains("DOWN"), wrongWay.message());
    assertFalse(backwards.isCalibrated(), "and nothing was saved: it still will not move");

    // The same travel the right way round is taken, and says the direction was checked.
    backwards.markStowedHere();
    backwards.beginHandTravel(true);
    slide(backwards, rest);
    slide(backwards, rest + 6.0);
    slide(backwards, rest);
    Deploy.HandResult rightWay = backwards.endHandTravel();
    assertTrue(rightWay.ok(), rightWay.message());
    assertTrue(rightWay.message().contains("right way round"), rightWay.message());

    // One carriage: the two sides must count alike. One of them counting backwards is refused.
    CANRegistry.clear();
    Deploy oneSide = new Deploy(Deploy.NOMINAL_TRAVEL_MOTOR_ROTATIONS, false);
    settle(oneSide);
    oneSide.beginHandTravel(true);
    var sides = oneSide.getMechanism().getDifferentialMechanism();
    for (double out : new double[] {0.0, 3.0, 6.0}) {
      sides.getLeader().setPosition(rest + out);
      sides.getFollower().setPosition(rest - out);
      Thread.sleep(40);
      settle(oneSide);
    }
    Deploy.HandResult split = oneSide.endHandTravel();
    assertFalse(split.ok(), split.message());
    assertTrue(split.message().contains("two sides counted differently"), split.message());

    // An intake that was out when the measuring began proves nothing either way, and is still measured.
    CANRegistry.clear();
    Deploy startedOut = new Deploy();
    slide(startedOut, 11.8);
    startedOut.beginHandTravel(true);
    slide(startedOut, 5.0);
    slide(startedOut, 11.8);
    Deploy.HandResult unchecked = startedOut.endHandTravel();
    assertTrue(unchecked.ok(), unchecked.message());
    assertTrue(unchecked.message().contains("Direction not checked"), unchecked.message());

    // ================= the hood =================

    Hood hood = new Hood(Hood.NOMINAL_TRAVEL_DEG, false);
    assertFalse(hood.hasHomed());
    hood.setAngleDeg(30.0);
    assertFalse(hood.hasHomed(), "no zero, no angle");
    hood.home();
    assertTrue(hood.hasHomed(), "switched on fully down: 11 degrees, with no drive");
    assertEquals("ASSUMED DOWN", hood.zeroFrom());
    assertEquals(Hood.MAX_ANGLE_DEG, hood.maxAngleDeg(), 1e-9, "unmeasured, the range is 581's");
    ask(hood, 99.0);
    assertEquals(Hood.MAX_ANGLE_DEG, hood.getAngleDeg(), 0.5);
    assertTrue(hood.atGoal(), "an angle past the range is at goal at the end of the range, as 581's");

    // ---- This hood's top stop turns out to be 28 degrees above the bottom one, not 34.
    ask(hood, 30.0);
    hood.beginHandTravel(false);
    hood.setAngleDeg(30.0);
    assertFalse(hood.hasHomed(), "while it is measured it takes no angle");
    turn(hood, 40.0);
    turn(hood, 12.0);   // fully down: wherever the count happened to be
    turn(hood, 40.0);   // fully up
    turn(hood, 20.0);   // and left part-way
    Hood.HandResult top = hood.endHandTravel();
    System.out.println("[travel] " + top.message());
    assertTrue(top.ok(), top.message());
    assertEquals(28.0, top.travelDeg(), 0.3);
    assertTrue(hood.isMeasured());
    assertEquals(11.0 + 28.0 - 2.0, hood.maxAngleDeg(), 0.3, "two degrees short of its own top stop");
    assertTrue(hood.hasHomed());
    assertEquals("MEASURED", hood.zeroFrom());
    ask(hood, 45.0);
    assertEquals(37.0, hood.getAngleDeg(), 0.5, "581's 45 would be 6 degrees past its top stop");

    // ---- A hood nobody moved keeps the zero and the range it had.
    hood.beginHandTravel(false);
    turn(hood, 37.0);
    turn(hood, 36.0);
    Hood.HandResult none = hood.endHandTravel();
    assertFalse(none.ok());
    assertTrue(hood.hasHomed());
    assertEquals(37.0, hood.maxAngleDeg(), 0.3);

    hood.markDownHere();
    assertEquals("MARKED DOWN", hood.zeroFrom());

    HAL.shutdown();
  }
}
