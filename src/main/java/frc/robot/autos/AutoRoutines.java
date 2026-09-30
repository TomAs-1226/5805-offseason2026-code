package frc.robot.autos;

import frc.lib.catalyst.command.CatalystCommand;
import frc.lib.catalyst.command.Commands;
import frc.lib.catalyst.subsystems.swerve.SwerveSubsystem;
import frc.lib.catalyst.util.AllianceFlipUtil;
import frc.robot.field.RebuiltField;
import frc.robot.managers.RobotManager;
import frc.robot.power.PowerManager;
import frc.robot.power.PowerState;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/**
 * Numbers' autonomous routines, reproducing team 581's 2026 REBUILT comp-bot autos
 * ({@code frc.robot.autos.auto_state_machines.*} in {@code team581/offseason-2026}) as the spec: the
 * same points, in the same order, asking for the same things (intake, prepare/score) at each - built
 * fresh on Catalyst's own primitives instead of 581's Trailblazer/PathPlanner-free path follower.
 *
 * <p><b>What was ported vs. rebuilt.</b> 581's autos drive named {@code AutoSegment}s: splines through
 * many intermediate waypoints, most there purely to shape the curve or dodge an obstacle for
 * Trailblazer's follower and carrying no request of their own. Catalyst has no spline follower here
 * (per the task: prefer {@code SwerveSubsystem.driveToPose}, a plain PID-to-pose, over porting 581's
 * library) so each 581 {@code AutoSegment} became <b>one {@code driveToPose} leg</b> to that segment's
 * most meaningful point - its marked point (e.g. {@code READY_TO_CROSS_BUMP}, {@code START_SHOOT_RQ},
 * {@code CANCEL_INTAKE_RQ}) where 581 had one, else a representative literal waypoint from partway
 * through it. The fine collection-area weave points are dropped; intake runs for the whole leg, same as
 * 581's {@code whileInState}. This keeps "which points, in what order, doing what" faithful without
 * pretending {@code driveToPose} is a spline follower.
 *
 * <p><b>Coordinates.</b> 581 authors every point in the <b>red</b>-alliance frame
 * ({@code Point.ofRed(...)}) and derives blue with {@code FieldUtil.pathflip} (a 180° rotation about
 * the field center). Numbers follows the opposite, Catalyst-native convention -
 * {@code AllianceFlipUtil}: author <b>blue</b>, flip for red. Every constant below is therefore 581's
 * literal red-frame pose, pathflipped by hand to blue (field 16.54 x 8.07 m - {@code FIELD_LENGTH_X}
 * and the depot/outpost bump-center geometry straight from 581's {@code FieldUtil}, cross-checked
 * against its own field width against its own mirror-symmetric Left/Right points, and against the hub
 * center Numbers' own {@code NumbersAiming.RED_HUB}/{@code BLUE_HUB}). {@link #configureField()} sets
 * {@code AllianceFlipUtil} to that same 8.07 m width - its built-in default is 8.21 m, which does not
 * match this field (see that method).
 *
 * <p><b>What was skipped - no hardware/subsystem for it yet.</b>
 *
 * <ul>
 *   <li>Bump-crossing gating ({@code BumpCrossingTracker}) and collision / stuck-on-ball recovery -
 *       both read an IMU pitch/roll Numbers' {@code RobotManager} does not have injected.
 *   <li>{@code hopperManager.setWantsSafeStow(true)} (581, between cycles) - not reachable through
 *       {@code RobotManager}'s public surface, and {@code stowDeployRequest()} is a different thing (a
 *       full operator stow, not a between-cycles safe stow).
 *   <li>{@code hopperManager.isShooting()} is not RobotManager's to give: the composition root's
 *       aimed shot ({@link AutoContext#aimedShot}) reads it for 581's 2 to 3.25 s shot window.
 * </ul>
 *
 * <p>None of the above were added to {@code RobotManager} - see {@link RobotRequest} for the requests
 * that do exist and are used.
 *
 * <p>No op-mode registration happens here (a separate task owns {@code RobotContainer}/{@code Robot}).
 * {@link Routine} is the clean surface for that: one enum constant per routine, each carrying a factory
 * with exactly the signature the task asked for.
 */
public final class AutoRoutines {

    private AutoRoutines() {}

    // ============================================================================================
    // Field geometry
    // ============================================================================================

    /** 581 FieldUtil.FIELD_LENGTH_X / AllianceFlipUtil's own default - the two agree. */
    private static final double FIELD_LENGTH_M = 16.54;

    /**
     * The real 2026 REBUILT field width, 581's {@code FieldUtil.FIELD_WIDTH_Y}. Derived here (581
     * does not publish it as a literal) from its own mirror-symmetric Left/Right auto points - e.g.
     * {@code LeftNormalAuto}'s (8.744, 2.021) vs. {@code RightNormalAuto}'s (8.744, 6.049): 2.021 +
     * 6.049 = 8.070 m, repeated across every Left/Right pair. Cross-checked against Numbers'
     * own {@code NumbersAiming}: {@code RED_HUB.y} (4.0346) is half of 8.0692, agreeing with 581 to
     * sub-cm.
     *
     * <p>{@code AllianceFlipUtil}'s own built-in default is 8.21 m - 14 cm wider than the real field.
     * Nothing in Numbers calls {@code AllianceFlipUtil.configure(...)} yet (grepped: zero hits), so
     * that mismatched default is still live. {@link #configureField()} corrects it; without that call
     * every point mirrored to Red here would land 14 cm off in Y.
     */
    private static final double FIELD_WIDTH_M = 8.07;

    /**
     * Sets {@code AllianceFlipUtil} to this field's true dimensions (see {@link #FIELD_WIDTH_M}).
     * Idempotent - safe to call from every routine factory, called once per actual auto run in
     * practice. Left uncalled, {@code AllianceFlipUtil}'s Y flip is wrong for every consumer of it, not
     * just autos; this is the first thing in the tree to use it.
     */
    private static void configureField() {
        // The field model's numbers (the 2026-rebuilt-welded layout's 16.541 x 8.069), so every configure
        // call in the robot agrees; the points above were mirrored with 16.54 x 8.07, a millimetre apart.
        AllianceFlipUtil.configure(
                RebuiltField.FIELD_LENGTH_X, RebuiltField.FIELD_WIDTH_Y, AllianceFlipUtil.Symmetry.ROTATIONAL);
    }

    // ============================================================================================
    // Driving tuning
    // ============================================================================================

    private static final double TRANSLATION_KP = 3.0; // matches CatalystX1's own X1Autos usage
    private static final double POSE_TOLERANCE_M = 0.05;

    private static final double COLLECT_DRIVE_TIMEOUT_S = 3.5;
    private static final double SHOOT_DRIVE_TIMEOUT_S = 3.0;
    private static final double CROSS_MIDLINE_TIMEOUT_S = 4.5;

    /**
     * 581's SHOOT_n window: at least 2 s, then until the hopper stops shooting, 3.25 s at most
     * ({@code (timeout(2.0) && !hopperManager.isShooting()) || timeout(3.25)}).
     */
    private static final double SHOT_MIN_S = 2.0;
    private static final double SHOT_MAX_S = 3.25;

    /** 581 {@code *SpecialAuto.STARTING_DELAY}, verbatim (a timing constant, not a path point). */
    private static final double STARTING_DELAY_S = 3.0;

    // ============================================================================================
    // Points - blue frame. Each comment gives 581's original red-frame literal for traceability.
    // ============================================================================================

    // --- Left normal (581 LeftNormalAuto: DEPOT side, three intake/shoot cycles) -----------------

    /** 581 LeftNormalAuto.getStartingPoint(): red (12.1, 0.47, 90 deg). */
    private static final Pose2d LEFT_START = bluePose(12.1, 0.47, 90);

    /** 581 intakeFirstCycle's first collection waypoint: red (8.744, 2.021, 115 deg). */
    private static final Pose2d LEFT_CYCLE1_COLLECT = bluePose(8.744, 2.021, 115);

    /** 581 SHOOT_X with RED_DEPOT_BUMP_CENTER.y - BUMP_OFFSET(-0.13): red (13.576, 2.605, 0 deg). */
    private static final Pose2d LEFT_SHOOT = bluePose(13.576, 2.605, 0);

    /** 581 defaultIntakeSecondCycle's first literal waypoint: red (10.628, 0.87, 140 deg). */
    private static final Pose2d LEFT_CYCLE2_COLLECT = bluePose(10.628, 0.87, 140);

    /** 581 intakeThirdCycle's first literal waypoint: red (9.6, 1.717, 130 deg). */
    private static final Pose2d LEFT_CYCLE3_COLLECT = bluePose(9.6, 1.717, 130);

    // --- Right normal (581 RightNormalAuto: OUTPOST side, mirror of Left) -------------------------

    /** 581 RightNormalAuto.getStartingPoint(): red (12.1, 7.6, -90 deg). */
    private static final Pose2d RIGHT_START = bluePose(12.1, 7.6, -90);

    /** red (8.744, 6.049, -115 deg). */
    private static final Pose2d RIGHT_CYCLE1_COLLECT = bluePose(8.744, 6.049, -115);

    /** SHOOT_X with RED_OUTPOST_BUMP_CENTER.y + BUMP_OFFSET(-0.13): red (13.576, 5.465, 0 deg). */
    private static final Pose2d RIGHT_SHOOT = bluePose(13.576, 5.465, 0);

    /** red (10.628, 7.2, -140 deg). */
    private static final Pose2d RIGHT_CYCLE2_COLLECT = bluePose(10.628, 7.2, -140);

    /** red (9.6, 6.353, -130 deg). */
    private static final Pose2d RIGHT_CYCLE3_COLLECT = bluePose(9.6, 6.353, -130);

    // --- Left special (581 LeftSpecialAuto: cross the midline, one cycle, second intake with no shot)

    /** 581 LeftSpecialAuto.getStartingPoint(): red (13.0, 0.47, 90 deg). */
    private static final Pose2d LEFT_SPECIAL_START = bluePose(13.0, 0.47, 90);

    /** intakeAcrossMidline's deepest far-side waypoint: red (6.123, 4.298, 90 deg). */
    private static final Pose2d LEFT_SPECIAL_FAR = bluePose(6.123, 4.298, 90);

    /** intakeAcrossMidline's CANCEL_INTAKE_RQ point: red (10.278, 2.475, -45 deg). */
    private static final Pose2d LEFT_SPECIAL_CANCEL_INTAKE = bluePose(10.278, 2.475, -45);

    /** driveBackAndShootOne's START_SHOOT_RQ point: red (14.0, 2.348, -40 deg). */
    private static final Pose2d LEFT_SPECIAL_SHOOT = bluePose(14.0, 2.348, -40);

    /** defaultSecondSegment: red (8.5, 6.814, 90 deg). */
    private static final Pose2d LEFT_SPECIAL_RETURN_FAR = bluePose(8.5, 6.814, 90);

    /** defaultSecondSegment's CANCEL_INTAKE_RQ point: red (8.5, 4.4, 90 deg). */
    private static final Pose2d LEFT_SPECIAL_RETURN_NEAR = bluePose(8.5, 4.4, 90);

    // --- Right special (581 RightSpecialAuto: mirror of Left special) ------------------------------

    /** 581 RightSpecialAuto.getStartingPoint(): red (13.0, 7.6, -90 deg). */
    private static final Pose2d RIGHT_SPECIAL_START = bluePose(13.0, 7.6, -90);

    /** red (6.123, 4.298, -90 deg). */
    private static final Pose2d RIGHT_SPECIAL_FAR = bluePose(6.123, 4.298, -90);

    /** red (10.278, 5.595, 45 deg). */
    private static final Pose2d RIGHT_SPECIAL_CANCEL_INTAKE = bluePose(10.278, 5.595, 45);

    /** red (14.0, 5.722, 40 deg). */
    private static final Pose2d RIGHT_SPECIAL_SHOOT = bluePose(14.0, 5.722, 40);

    /** red (8.5, 6.814, -90 deg). */
    private static final Pose2d RIGHT_SPECIAL_RETURN_FAR = bluePose(8.5, 6.814, -90);

    /** red (8.5, 4.4, -90 deg). */
    private static final Pose2d RIGHT_SPECIAL_RETURN_NEAR = bluePose(8.5, 4.4, -90);

    /** DoNothingAuto's own starting point is already blue in 581's source: {@code Point.ofBlue(kZero)}. */
    private static final Pose2d DO_NOTHING_START = Pose2d.kZero;

    /**
     * 581's literal is red; store it as blue by pathflipping by hand ({@code FIELD_LENGTH_M - x},
     * {@code FIELD_WIDTH_M - y}, {@code deg + 180}) so {@link AllianceFlipUtil#flip(Pose2d)} - the
     * inverse of the same transform - reconstructs 581's exact number when this routine runs on Red.
     */
    /**
     * 581's two auto shooting spots (LEFT_SHOOT, RIGHT_SHOOT), blue frame: about 2.2 m from the hub, clear of the
     * trench and the bump. Where the driver's go-shoot button takes the robot.
     */
    public static List<Pose2d> shootingSpotsBlue() {
        return List.of(LEFT_SHOOT, RIGHT_SHOOT);
    }

    private static Pose2d bluePose(double redX, double redY, double redDeg) {
        double blueX = FIELD_LENGTH_M - redX;
        double blueY = FIELD_WIDTH_M - redY;
        double blueDeg = normalizeDegrees(redDeg + 180.0);
        return new Pose2d(blueX, blueY, Rotation2d.fromDegrees(blueDeg));
    }

    private static double normalizeDegrees(double deg) {
        double d = deg % 360.0;
        if (d > 180.0) {
            d -= 360.0;
        } else if (d <= -180.0) {
            d += 360.0;
        }
        return d;
    }

    // ============================================================================================
    // Step lists - pure data. Package-visible so AutoRoutinesTest can check them directly.
    // ============================================================================================

    static List<RoutineStep> doNothingSteps() {
        // 581 DoNothingAuto.afterTransition(DO_NOTHING): home the deploy and the hood, then sit.
        return List.of(
                new RoutineStep.Request(RobotRequest.HOME_DEPLOY),
                new RoutineStep.Request(RobotRequest.HOME_HOOD));
    }

    static List<RoutineStep> leftNormalSteps() {
        List<RoutineStep> steps = new ArrayList<>();
        steps.add(new RoutineStep.Request(RobotRequest.HOME_DEPLOY));
        steps.add(new RoutineStep.Request(RobotRequest.HOME_HOOD));
        steps.addAll(cycle("Cycle 1", LEFT_CYCLE1_COLLECT, LEFT_SHOOT, PowerState.AUTO_FIRST_SEGMENT));
        steps.addAll(cycle("Cycle 2", LEFT_CYCLE2_COLLECT, LEFT_SHOOT, PowerState.PRIORITIZE_INTAKE));
        steps.addAll(cycle("Cycle 3", LEFT_CYCLE3_COLLECT, LEFT_SHOOT, PowerState.PRIORITIZE_INTAKE));
        return List.copyOf(steps);
    }

    static List<RoutineStep> rightNormalSteps() {
        List<RoutineStep> steps = new ArrayList<>();
        steps.add(new RoutineStep.Request(RobotRequest.HOME_DEPLOY));
        steps.add(new RoutineStep.Request(RobotRequest.HOME_HOOD));
        steps.addAll(cycle("Cycle 1", RIGHT_CYCLE1_COLLECT, RIGHT_SHOOT, PowerState.AUTO_FIRST_SEGMENT));
        steps.addAll(cycle("Cycle 2", RIGHT_CYCLE2_COLLECT, RIGHT_SHOOT, PowerState.PRIORITIZE_INTAKE));
        steps.addAll(cycle("Cycle 3", RIGHT_CYCLE3_COLLECT, RIGHT_SHOOT, PowerState.PRIORITIZE_INTAKE));
        return List.copyOf(steps);
    }

    /**
     * One 581 intake-cycle: {@code INTAKE_*_CYCLE} (drive there, intake running) then {@code
     * CROSS_BUMP_TO_SHOOT_*}/{@code SHOOT_*} (warm up while closing in, request the score, dwell). 581
     * idles the shooter while transiting back out to collect again ({@code
     * DEFAULT_INTAKE_SECOND_CYCLE}/{@code INTAKE_THIRD_CYCLE}'s {@code robotManager.idleRequest()}) -
     * matched by the trailing {@code IDLE} here, which also covers cycle 1 (581 has no explicit idle
     * there, but nothing is spinning yet either, so it is a no-op).
     *
     * <p>The collect leg asks the power manager for {@code intakePower} first: 581's first intake
     * segment runs at AUTO_FIRST_SEGMENT and the later ones at PRIORITIZE_INTAKE. The shot is an
     * {@link RoutineStep.AimedShot}: the leg arrives at the path's heading, and the aim turns the
     * robot onto the hub while RobotManager scores.
     */
    private static List<RoutineStep> cycle(
            String label, Pose2d collectBlue, Pose2d shootBlue, PowerState intakePower) {
        return List.of(
                new RoutineStep.Power(intakePower),
                new RoutineStep.Request(RobotRequest.START_INTAKE),
                new RoutineStep.DriveTo(label + " collect", collectBlue, COLLECT_DRIVE_TIMEOUT_S),
                new RoutineStep.Request(RobotRequest.STOP_INTAKE),
                new RoutineStep.Request(RobotRequest.WARMUP_SCORE),
                new RoutineStep.DriveTo(label + " shoot", shootBlue, SHOOT_DRIVE_TIMEOUT_S),
                new RoutineStep.Request(RobotRequest.PREPARE_SCORE),
                new RoutineStep.AimedShot(SHOT_MIN_S, SHOT_MAX_S),
                new RoutineStep.Request(RobotRequest.IDLE));
    }

    static List<RoutineStep> leftSpecialSteps() {
        return specialSteps(
                LEFT_SPECIAL_FAR,
                LEFT_SPECIAL_CANCEL_INTAKE,
                LEFT_SPECIAL_SHOOT,
                LEFT_SPECIAL_RETURN_FAR,
                LEFT_SPECIAL_RETURN_NEAR);
    }

    static List<RoutineStep> rightSpecialSteps() {
        return specialSteps(
                RIGHT_SPECIAL_FAR,
                RIGHT_SPECIAL_CANCEL_INTAKE,
                RIGHT_SPECIAL_SHOOT,
                RIGHT_SPECIAL_RETURN_FAR,
                RIGHT_SPECIAL_RETURN_NEAR);
    }

    /**
     * 581 *SpecialAuto: {@code STARTING_WITH_DELAY} (home, wait 3 s) -&gt; {@code
     * INTAKE_ACROSS_MIDLINE} (intake, cross to the far side and back near the hub) -&gt; {@code
     * DRIVE_BACK_1}/{@code SHOOT_1} (cancel intake, warm up, drive to the shot, request score, dwell)
     * -&gt; {@code DEFAULT_SECOND_INTAKE_SEGMENT} (intake again, weave back) -&gt; {@code DONE} (idle).
     * 581 never re-shoots the second cycle's fuel in auto - {@code DONE} only idles - so neither does
     * this.
     */
    private static List<RoutineStep> specialSteps(
            Pose2d farBlue, Pose2d cancelIntakeBlue, Pose2d shootBlue, Pose2d returnFarBlue, Pose2d returnNearBlue) {
        return List.of(
                new RoutineStep.Request(RobotRequest.HOME_DEPLOY),
                new RoutineStep.Request(RobotRequest.HOME_HOOD),
                new RoutineStep.WaitSeconds(STARTING_DELAY_S),
                new RoutineStep.Power(PowerState.AUTO_FIRST_SEGMENT),
                new RoutineStep.Request(RobotRequest.START_INTAKE),
                new RoutineStep.DriveTo("Cross midline", farBlue, CROSS_MIDLINE_TIMEOUT_S),
                new RoutineStep.DriveTo("Back toward hub", cancelIntakeBlue, CROSS_MIDLINE_TIMEOUT_S),
                new RoutineStep.Request(RobotRequest.STOP_INTAKE),
                new RoutineStep.Request(RobotRequest.WARMUP_SCORE),
                new RoutineStep.DriveTo("Drive back and shoot", shootBlue, SHOOT_DRIVE_TIMEOUT_S),
                new RoutineStep.Request(RobotRequest.PREPARE_SCORE),
                new RoutineStep.AimedShot(SHOT_MIN_S, SHOT_MAX_S),
                new RoutineStep.Request(RobotRequest.IDLE),
                new RoutineStep.Request(RobotRequest.START_INTAKE),
                new RoutineStep.DriveTo("Second intake far", returnFarBlue, COLLECT_DRIVE_TIMEOUT_S),
                new RoutineStep.DriveTo("Second intake near", returnNearBlue, COLLECT_DRIVE_TIMEOUT_S),
                new RoutineStep.Request(RobotRequest.STOP_INTAKE),
                new RoutineStep.Request(RobotRequest.IDLE));
    }

    // ============================================================================================
    // Step list -> CatalystCommand
    // ============================================================================================

    private static CatalystCommand toCommand(List<RoutineStep> steps, AutoContext ctx) {
        List<Command> commands = new ArrayList<>();
        for (RoutineStep step : steps) {
            commands.add(
                    switch (step) {
                        case RoutineStep.DriveTo d -> driveCommand(d, ctx.drive(), ctx.red());
                        case RoutineStep.Request r -> Commands.runOnce(requestAction(r.request(), ctx.robotManager()))
                                .withName(r.request().name());
                        case RoutineStep.WaitSeconds w -> Commands.waitSeconds(w.seconds());
                        case RoutineStep.AimedShot a -> ctx.aimedShot() != null
                                ? ctx.aimedShot().shoot(a.minSeconds(), a.maxSeconds())
                                : Commands.waitSeconds(a.maxSeconds());
                        case RoutineStep.Power p -> Commands.runOnce(() -> {
                                    if (ctx.power() != null) {
                                        ctx.power().request(p.state());
                                    }
                                })
                                .withName("Power " + p.state().name());
                    });
        }
        return Commands.sequence(commands.toArray(Command[]::new));
    }

    private static CatalystCommand driveCommand(RoutineStep.DriveTo step, SwerveSubsystem drive, BooleanSupplier red) {
        return drive.driveToPose(() -> mirrored(step.blueTarget(), red), TRANSLATION_KP, POSE_TOLERANCE_M)
                .withTimeout(step.timeoutSeconds())
                .withName(step.label());
    }

    /** {@code AllianceFlipUtil.flip} always flips; gate it on the routine's own {@code red}, not RobotState. */
    private static Pose2d mirrored(Pose2d blue, BooleanSupplier red) {
        return red.getAsBoolean() ? AllianceFlipUtil.flip(blue) : blue;
    }

    private static Runnable requestAction(RobotRequest request, RobotManager robotManager) {
        return switch (request) {
            case HOME_DEPLOY -> robotManager::homeDeployRequest;
            case HOME_HOOD -> robotManager::homeShooterHoodRequest;
            case START_INTAKE -> robotManager::startIntake;
            case STOP_INTAKE -> robotManager::stopIntake;
            case WARMUP_SCORE -> robotManager::warmupScoreRequest;
            case PREPARE_SCORE -> robotManager::prepareScoreRequest;
            case IDLE -> robotManager::idleRequest;
        };
    }

    // ============================================================================================
    // Public surface: one factory per routine, named and listable.
    // ============================================================================================

    /**
     * What a routine drives and asks: the swerve, RobotManager, the power manager (null: no power
     * requests), the alliance, and the aimed shot (null: a plain wait of the longest shot).
     */
    public record AutoContext(
            SwerveSubsystem drive,
            RobotManager robotManager,
            PowerManager power,
            BooleanSupplier red,
            AimedShot aimedShot) {}

    /**
     * A command that holds the robot where it is and lets the aim turn it onto the shot: for {@code
     * minSeconds}, then until the hopper has stopped shooting, and {@code maxSeconds} at most.
     */
    @FunctionalInterface
    public interface AimedShot {
        CatalystCommand shoot(double minSeconds, double maxSeconds);
    }

    @FunctionalInterface
    public interface Factory {
        CatalystCommand build(AutoContext ctx);
    }

    /**
     * Every routine Numbers can run in auto, each a named {@link Factory}. A composition root
     * registers these as {@code @Autonomous} op modes (or a dashboard chooser); this class does
     * neither.
     */
    public enum Routine {
        DO_NOTHING("Do nothing", DO_NOTHING_START, AutoRoutines::doNothing),
        LEFT_NORMAL("Left normal", LEFT_START, AutoRoutines::leftNormal),
        RIGHT_NORMAL("Right normal", RIGHT_START, AutoRoutines::rightNormal),
        LEFT_SPECIAL("Left special", LEFT_SPECIAL_START, AutoRoutines::leftSpecial),
        RIGHT_SPECIAL("Right special", RIGHT_SPECIAL_START, AutoRoutines::rightSpecial);

        /** Dashboard/DS-facing name. */
        public final String label;

        /** Where 581 expects the robot set down, blue frame; mirror with {@code AllianceFlipUtil} for Red. */
        public final Pose2d startBlue;

        private final Factory factory;

        Routine(String label, Pose2d startBlue, Factory factory) {
            this.label = label;
            this.startBlue = startBlue;
            this.factory = factory;
        }

        public CatalystCommand build(AutoContext ctx) {
            return factory.build(ctx);
        }
    }

    public static CatalystCommand doNothing(AutoContext ctx) {
        configureField();
        return toCommand(doNothingSteps(), ctx).withName(Routine.DO_NOTHING.label);
    }

    public static CatalystCommand leftNormal(AutoContext ctx) {
        configureField();
        return toCommand(leftNormalSteps(), ctx).withName(Routine.LEFT_NORMAL.label);
    }

    public static CatalystCommand rightNormal(AutoContext ctx) {
        configureField();
        return toCommand(rightNormalSteps(), ctx).withName(Routine.RIGHT_NORMAL.label);
    }

    public static CatalystCommand leftSpecial(AutoContext ctx) {
        configureField();
        return toCommand(leftSpecialSteps(), ctx).withName(Routine.LEFT_SPECIAL.label);
    }

    public static CatalystCommand rightSpecial(AutoContext ctx) {
        configureField();
        return toCommand(rightSpecialSteps(), ctx).withName(Routine.RIGHT_SPECIAL.label);
    }
}
