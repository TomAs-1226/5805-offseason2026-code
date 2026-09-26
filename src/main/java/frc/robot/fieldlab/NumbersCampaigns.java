package frc.robot.fieldlab;

import frc.lib.catalyst.fieldlab.Procedures;
import frc.lib.catalyst.fieldlab.TestCampaign;
import frc.lib.catalyst.fieldlab.TestProcedure;
import frc.lib.catalyst.fieldlab.TestStep;

import frc.robot.Constants;
import frc.robot.Numbers;
import frc.robot.TunerConstants;
import frc.robot.hood.HoodConfig;
import frc.robot.shooter.ShooterConfig;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.Units;
import org.wpilib.command3.Command;

import java.util.ArrayList;
import java.util.List;

/**
 * What Numbers measures on a real field, and in what order.
 *
 * <h2>Why this exists at all</h2>
 *
 * <p>Almost every number this robot depends on is currently someone else's. {@code TunerConstants}
 * carries {@code kSlipCurrent} as a placeholder of 120 A, which is Tuner X's default and not a
 * measurement; {@code kWheelRadius} as 2.0 in from CAD; {@code kCoupleRatio} and
 * {@code kDriveGearRatio} as team 581's Tuner X output; and all four wheel-zero offsets as 0.0 until
 * bring-up writes them. The shot tables in {@code ShooterConfig} and {@code HoodConfig} were measured
 * on 581's robot, with 581's shooter, at 581's hood angles.
 *
 * <p>{@code DriveGuard} already refuses to drive while any of those is unset, which is the right
 * behaviour and also the reason the field day matters: the robot is telling us it does not know its
 * own dimensions. This campaign is the afternoon that answers it.
 *
 * <h2>Order is priority order</h2>
 *
 * <p>The campaign will be cut short — it always is — so the ordering is a decision about what to risk,
 * not a schedule. Wheel radius first, because every distance the robot believes is scaled by it and
 * getting it wrong makes every later measurement wrong in the same direction. Slip current second,
 * because above it the odometry is measuring a wheel spinning on carpet. Feedforward third. Only then
 * odometry drift, which is meaningless until those three are right. The shot map last of the
 * measurements, because it is the longest and the most interruptible.
 *
 * @see frc.lib.catalyst.fieldlab.CampaignRunner
 */
public final class NumbersCampaigns {

    private NumbersCampaigns() {}

    /**
     * The same follower gains the autos use, so a campaign leg drives the way a match does.
     *
     * <p>Copied rather than shared because {@code AutoRoutines} keeps them private, and a campaign
     * quietly using different gains than the autos would measure a drivetrain nobody runs.
     */
    private static final double TRANSLATION_KP = 5.0;

    private static final double POSE_TOLERANCE_M = 0.05;

    /**
     * What the robot currently believes the slip current is.
     *
     * <p>Read through {@code TunerConstants}' accessor, so it reflects whatever a previous calibration
     * wrote rather than the 120 A placeholder — a campaign that reported the placeholder after a real
     * calibration had run would be describing a robot from before the last field day.
     */
    private static double currentSlipAmps() {
        return TunerConstants.slipCurrentAmps();
    }

    /** Centre of the robot to a module, from {@code Constants.Chassis}. */
    private static double driveBaseRadiusMeters() {
        double x = Units.inchesToMeters(Constants.Chassis.MODULE_X_IN);
        double y = Units.inchesToMeters(Constants.Chassis.MODULE_Y_IN);
        return Math.hypot(x, y);
    }

    /**
     * The full field day: about an hour and a half of measurement, checkpointed per procedure.
     *
     * <p>Longer than a field slot on purpose. The runner banks each procedure as it finishes and
     * resumes where it stopped, so over-planning costs nothing and the ordering decides what actually
     * gets done. Running out of time is the expected ending.
     */
    public static TestCampaign fieldDay(Numbers robot) {
        List<TestProcedure> all = new ArrayList<>();

        all.add(Procedures.wheelRadius(
                robot.drive,
                TunerConstants.wheelRadiusMeters(),
                driveBaseRadiusMeters()));

        all.add(Procedures.slipCurrent(robot.drive, currentSlipAmps()));

        // 12 m of runway: a REBUILT field is 16.541 m long, and a sweep wants to stop well short of
        // the far wall rather than discover the wall.
        all.add(Procedures.driveFeedforward(robot.driveSysId, 12.0));

        all.add(Procedures.odometryDrift(robot.drive, () -> squareLoop(robot), 24.0));

        // Before anything that moves the hood: an unhomed hood silently ignores every angle it is
        // given, and reports atGoal() false forever, so a sweep would burn its cap on every row and
        // measure nothing. See homing().
        all.add(homing(robot));

        all.add(shotMap(robot));
        all.add(hoodSweep(robot));
        // Deliberately no aim-settle procedure here; see the note on aimSettleBelongsInTeleop().

        all.add(Procedures.thermalSoak(() -> squareLoop(robot), 24.0, 8.0));

        return TestCampaign.builder("Numbers field day").add(all.toArray(new TestProcedure[0])).build();
    }

    /**
     * A shorter campaign for a half-hour slot: the three calibrations and drift, nothing else.
     *
     * <p>What to run if the field time is uncertain. It answers "does this drivetrain know its own
     * dimensions", which is the question that blocks everything else.
     */
    public static TestCampaign drivetrainOnly(Numbers robot) {
        return TestCampaign.builder("Numbers drivetrain")
                .add(Procedures.drivetrainBasics(
                                robot.drive,
                                robot.driveSysId,
                                TunerConstants.wheelRadiusMeters(),
                                driveBaseRadiusMeters(),
                                currentSlipAmps(),
                                12.0,
                                () -> squareLoop(robot),
                                24.0)
                        .toArray(new TestProcedure[0]))
                .build();
    }

    /**
     * A closed loop the robot drives and returns from, for the drift measurement.
     *
     * <p>A square rather than a straight there-and-back, because a there-and-back cancels a scale
     * error on the way home: drive 4 m too short and come back 4 m too short and you finish on your
     * mark with 8 m of error nobody can see. A square accumulates it in two axes and leaves it on the
     * floor where a tape can find it.
     *
     * <p>Four 3 m sides via {@code driveToPose}, which is Catalyst's own follower — this robot uses no
     * foreign path library.
     */
    private static Command squareLoop(Numbers robot) {
        Pose2d start = robot.drive.getPose();
        double side = 3.0;
        Pose2d[] corners = {
            new Pose2d(start.getX() + side, start.getY(), start.getRotation()),
            new Pose2d(start.getX() + side, start.getY() + side, start.getRotation()),
            new Pose2d(start.getX(), start.getY() + side, start.getRotation()),
            start,
        };
        Command loop = robot.drive.driveToPose(() -> corners[0], TRANSLATION_KP, POSE_TOLERANCE_M);
        for (int i = 1; i < corners.length; i++) {
            final int leg = i;
            loop = loop.andThen(robot.drive.driveToPose(() -> corners[leg], TRANSLATION_KP, POSE_TOLERANCE_M))
                    .named("square leg " + leg);
        }
        return loop;
    }

    /**
     * Home the hood and the deploy, because everything after this silently does nothing without it.
     *
     * <p>This procedure exists because of a specific failure that is invisible until the data is
     * useless. {@code Hood.setAngleDeg} is guarded on {@code hasHomed()} and does nothing when it is
     * false; {@code Hood.atGoal()} returns false <em>forever</em> when unhomed. So on a robot that
     * booted and was never homed, the shot map holds no angle, its readiness check never becomes true,
     * every row runs to its 8-second cap, and the operator scores thirty misses and concludes the shot
     * tables are wrong. Nothing anywhere says "the hood is unhomed".
     *
     * <p>So the campaign homes it rather than assuming someone ran the bring-up mode first. Both
     * mechanisms now have their own homing timeout and raise an error alert on failure, so a home that
     * cannot find its stop says so instead of pushing forever.
     *
     * <p>The loop calls {@code home()} every tick, which is what both mechanisms' homing state machines
     * expect — a single call only starts it.
     */
    private static TestProcedure homing(Numbers robot) {
        return TestProcedure.builder("homing", "Home the hood and deploy")
                .why("An unhomed hood ignores every angle it is given and reports atGoal() false forever,"
                        + " so every later procedure that moves it would run to its cap and record"
                        + " nothing - while looking exactly like a shot table that is badly wrong.")
                .needsBattery(12.0)
                .step(TestStep.Confirm.of("clear of the hood and the deploy - both drive into their stops"))
                .step(TestStep.Act.of("home the hood", () -> homeHood(robot), HOMING_CAP_S))
                .step(TestStep.Act.of("home the deploy", () -> homeDeploy(robot), HOMING_CAP_S))
                .step(TestStep.Measure.of(
                        "are both homed? (the dashboard shows Hood/State and Deploy state) 1 = yes, 0 = no",
                        "both-homed", "bool", 0.0, 1.0))
                .build();
    }

    /** Long enough for both mechanisms' own internal timeouts (4 s hood, 6 s deploy) to fire first. */
    private static final double HOMING_CAP_S = 10.0;

    private static Command homeHood(Numbers robot) {
        return Command.noRequirements(co -> {
                    while (!robot.hood.hasHomed()) {
                        // Every tick: a single call only enters the homing state, and the mechanism's own
                        // timeout is what ends a home that never finds its stop.
                        robot.hood.home();
                        co.yield();
                    }
                })
                .named("home the hood");
    }

    private static Command homeDeploy(Numbers robot) {
        return Command.noRequirements(co -> {
                    while (!robot.deploy.hasHomed()) {
                        robot.deploy.home();
                        robot.deploy.periodic();
                        co.yield();
                    }
                })
                .named("home the deploy");
    }

    /**
     * The shot map: the hour-filler, and the procedure that replaces 581's tables with ours.
     *
     * <p>Sweeps the distances the existing table is keyed at, commanding the hood angle and flywheel
     * speed that table currently asks for, and has a person score each shot. What comes out is not a
     * new table directly — it is the evidence for one: the distances where the inherited numbers
     * already work, and the distances where they do not.
     *
     * <p>Scored 1 for in, 0.5 for a rim, 0 for a miss, because "did it go in" is the only judgement a
     * person can make reliably from the side of a field and half credit is what distinguishes "close"
     * from "wrong".
     */
    private static TestProcedure shotMap(Numbers robot) {
        List<Procedures.Setpoint> setpoints = new ArrayList<>();
        // The table's own keys, so the sweep asks the robot to do exactly what a match would ask.
        for (double metres : new double[] {2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0, 5.5, 6.0, 7.0}) {
            double rpm = ShooterConfig.DISTANCE_TO_SCORE_RPM.get(metres);
            double deg = HoodConfig.DISTANCE_TO_SCORE_DEG.get(metres);
            setpoints.add(new Procedures.Setpoint(String.format("%.1f m", metres), metres, deg, rpm));
        }

        return Procedures.sweep(
                "shot-map",
                "Shot map: 581's table, measured on this robot",
                robot.hood::setAngleDeg,
                rpm -> robot.shooter.setTarget(rpm / 60.0),
                () -> robot.shooter.atSpeed() && robot.hood.atGoal(),
                () -> feedOneBall(robot),
                setpoints,
                "1 = in, 0.5 = rim, 0 = miss");
    }

    /**
     * The hood's own sweep, at one distance, to separate two failures the shot map cannot.
     *
     * <p>If the shot map misses everywhere, the table could be wrong about speed or wrong about angle,
     * and one sweep of the whole map cannot say which. Holding the distance and the speed and walking
     * the angle through the table's neighbours does: whichever angle scores is the one the table should
     * have said.
     */
    private static TestProcedure hoodSweep(Numbers robot) {
        double metres = 4.0;
        double rpm = ShooterConfig.DISTANCE_TO_SCORE_RPM.get(metres);
        double table = HoodConfig.DISTANCE_TO_SCORE_DEG.get(metres);

        List<Procedures.Setpoint> setpoints = new ArrayList<>();
        for (double offset : new double[] {-6, -4, -2, 0, 2, 4, 6}) {
            setpoints.add(new Procedures.Setpoint(
                    String.format("%+.0f deg", offset), table + offset, table + offset, rpm));
        }

        return Procedures.sweep(
                "hood-sweep",
                String.format("Hood angle sweep at %.1f m, %.0f RPM", metres, rpm),
                robot.hood::setAngleDeg,
                r -> robot.shooter.setTarget(r / 60.0),
                () -> robot.shooter.atSpeed() && robot.hood.atGoal(),
                () -> feedOneBall(robot),
                setpoints,
                "1 = in, 0.5 = rim, 0 = miss");
    }

    /**
     * Why there is no aim-settle procedure here, and where that measurement belongs.
     *
     * <p>There was one. It stepped the robot's heading away from the goal and timed the return, meaning
     * to turn the open turret-jitter question — a predictive aim that jittered about twice as much as the
     * simpler one it replaced — from an argument about feel into a settle time and an overshoot in
     * degrees. That is still worth measuring. It cannot be measured here, for two reasons, and the
     * second one is fatal rather than fixable:
     *
     * <ol>
     *   <li>A campaign runs with the managers paused, and {@code Numbers.updateAim()} is inside the
     *       managers' block. So {@code ShotAim} never ticks during a campaign and there is no aim to
     *       settle. That alone could be worked around.
     *   <li><b>The step itself was driven by {@code driveToPose}.</b> So what it timed was
     *       {@code driveToPose}'s heading controller returning to a commanded angle — not
     *       {@code ShotAim} and {@code AimedDrive}'s facing request tracking a moving bearing. Those are
     *       different controllers with different gains. The procedure would have produced clean,
     *       plausible, precisely wrong numbers, and they would have been used to judge the aim.
     * </ol>
     *
     * <p>A number that looks like a measurement of the thing you care about, and is a measurement of
     * something else, is worse than no number: it ends the argument in the wrong place.
     *
     * <p><b>Where it belongs.</b> The aim only exists while the robot is in teleop with the managers
     * running and {@code ShotAim} active, so the measurement has to happen there: drive the robot with
     * the aim engaged and record it, then read the settle out of the log. Everything needed is already
     * built — {@code AimPublisher} puts {@code Aim/HeadingErrorDeg}, {@code Aim/Ready} and the rest on
     * NetworkTables every loop, and both Catalyst Console's run recorder and the tablet's recorder
     * capture any announced numeric topic. That is a recording task, not a campaign procedure, and it
     * wants a human driving.
     */
    private static void aimSettleBelongsInTeleop() {
        // Intentionally empty: this exists to carry the note above next to the campaign it was cut from.
    }

    /**
     * Put one ball through the shooter.
     *
     * <p><b>Drives the feeder and conveyor directly, not through {@code HopperManager}.</b> That is not a
     * shortcut, it is the only thing that works here: a campaign runs with the managers paused (see
     * {@code Robot.FieldLab}), so {@code HopperManager.periodic()} is not being called and a
     * {@code feedRequest()} would be recorded and never acted on. The first version of this did exactly
     * that — the sweep would have held every hood angle and flywheel speed correctly and never fired a
     * single ball.
     *
     * <p>The conveyor runs with the feeder because the feeder alone only pushes what is already staged
     * above it; without it the first shot of a sweep works and the rest are dry.
     *
     * <p>Left as the simplest thing that fires: both on for a fixed time, then off. A cleverer version
     * would watch the tower sensor, and would then be measuring the sensor as well as the shot — the
     * wrong experiment for a table that only wants to know where the ball landed.
     */
    private static Command feedOneBall(Numbers robot) {
        return Command.noRequirements(co -> {
                    robot.feeder.shoot();
                    robot.conveyor.shoot();
                    co.wait(org.wpilib.units.Units.Seconds.of(FEED_SECONDS));
                    robot.feeder.idle();
                    robot.conveyor.idle();
                })
                .named("feed one");
    }

    /**
     * How long the feeder runs per shot, seconds.
     *
     * <p>Assumed, not measured: long enough to clear one ball at 10 V and short enough not to send two.
     * The shot map's own operator scores will show if it is sending more than one — a row scored as a
     * miss with two balls in the air is a feed-time problem, not a table problem.
     */
    private static final double FEED_SECONDS = 0.6;
}
