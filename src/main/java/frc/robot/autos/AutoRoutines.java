package frc.robot.autos;

import frc.lib.catalyst.command.CatalystCommand;
import frc.lib.catalyst.command.Commands;
import frc.lib.catalyst.logging.CatalystLog;
import frc.lib.catalyst.subsystems.swerve.SwerveSubsystem;
import frc.lib.catalyst.util.AllianceFlipUtil;
import frc.robot.field.RebuiltField;
import frc.robot.Constants;
import frc.robot.TunerConstants;
import frc.robot.managers.RobotManager;
import frc.robot.power.PowerManager;
import frc.robot.power.PowerState;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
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
 * ({@code Point.ofRed(...)}) and derives blue with {@code FieldUtil.pathflip} (a 180Â° rotation about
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

    // --- Trench out, bump in: two sweeps of the neutral-zone Fuel toward the middle (5805's own) -----
    //
    // Four routines: left and right, each shallow or deep. As the drive team laid it out, 2026-10-07:
    //
    //   1. Start as far forward as the rules allow - the bumper on the edge of the starting line - in
    //      the trench's mouth, sideways on, the intake toward the hub.
    //   2. Out through the trench and across the top of the Fuel, turning as it goes until the intake
    //      faces back toward our hub. The turn is finished before the centre line: other robots are
    //      there, and a robot still swinging round is the one that gets hit.
    //   3. Sweep back toward the hub with the intake leading, at an angle to the hub's line so it runs
    //      through the Fuel: what it takes in it keeps, and what it misses is herded toward our side.
    //   4. Keep the collection heading and intake out; correct position and cross sideways.
    //   5. Once the whole deployed intake is clear of the ramp, aim the rear shooter at the hub
    //      while the path continues into the moving volley.
    //   6. Back over the open bump with the intake out, then sweep further toward the field's
    //      middle (the geometric middle, y 4.03 - not the centre line).
    //
    // Left is the depot side: the blue driver's left, high y. Right is the outpost side and is the left
    // path reflected across the field's long centre line, point for point.
    //
    // The numbers the points are built from (RebuiltField, the 2026 welded layout):
    //   trench, bump and hub share x = 4.626; a trench runs x 4.03 to 5.22 and is 1.243 m wide
    //   the depot trench is y 6.826 to 8.069; the barrier beside it y 6.521 to 6.826; the bump y 4.667 to 6.521
    //   the Fuel in the neutral zone lies x 7.36 to 9.18, y 1.42 to 6.65; the centre line is x 8.27
    //   Numbers over its bumpers is 0.864 long by 0.902 wide, and the intake reaches 0.17 past the front

    /**
     * The trench's line: the middle of its width for a robot going through sideways-on over its
     * bumpers, 19 cm clear each side. The intake is in whenever the robot is under it.
     */
    private static final double TRENCH_Y = 7.45;

    /**
     * Where the robot is set down: sideways on, so half its width (0.451 m) is behind its centre, and
     * its rear bumper on the starting line's edge at x 3.978. As far forward as it may start.
     */
    private static final double START_X = 4.43;

    /** The first point past the trench: turns start here. */
    private static final double TRENCH_EXIT_X = 5.75;

    /** The bump travel lane, 13 cm toward the hub from its centre as 581 uses. */
    private static final double BUMP_Y = 5.464;

    /** Fully clear of the bump and its stopping distance: the moving return's endpoint. */
    private static final double BUMP_OFF_X = 2.10;

    /** Pass two continues another 25 cm homeward, farther from both the hub and ramp. */
    private static final double SECOND_SHOT_STOP_X = BUMP_OFF_X - .25;

    /** The heading the moving shot begins at: the back at the hub, led for the robot's own speed. */
    private static final double SHOT_START_DEG = 150;

    /**
     * Where the moving shot ends and the next pass begins: in front of the trench's mouth, a robot
     * length short of it and outside the zone round the trench where RobotManager will not shoot.
     * Finish farther from the trench rather than spend the volley crawling toward its low ceiling;
     * the next path approaches the same guarded trench mouth after the stationary shot completes.
     */
    private static final double TRENCH_MOUTH_X = BUMP_OFF_X;
    private static final double TRENCH_MOUTH_Y = BUMP_Y;

    /** How near the trench's line the robot must be, and (PathFollower) square, before it goes in. */
    private static final double TRENCH_GATE_M = 0.10;

    /** The same for a bump, which is twice the robot's width. */
    private static final double BUMP_GATE_M = 0.30;

    /**
     * Reserve the verified short second pass, including its volley and a little route margin.
     * Collision or slow retraction can still force the routine's independent 19.8 s abort.
     */
    static final double AUTO_DEADLINE_S = 19.8;
    /** Commands v3 cancellation unwinds cooperatively; leave time to neutralize after the last volley. */
    static final double FINAL_VOLLEY_CLEANUP_S = .35;

    /** A preload-only center fallback. 77 inches is travel, not the final hub distance. */
    public static final double CENTER_RETREAT_M = 77 * .0254;
    static final double CENTER_MAX_SPEED_MPS = 1.2;
    static final double CENTER_STOW_TIMEOUT_S = 3.0;
    static final double CENTER_DRIVE_TIMEOUT_S = 4.0;

    public static Pose2d centerStart(boolean red) {
        configureField();
        Pose2d blue = new Pose2d(3.55, RebuiltField.BLUE_HUB_CENTER.getY(),
                Rotation2d.fromDegrees(180));
        return red ? AllianceFlipUtil.flip(blue) : blue;
    }

    static List<PathPoint> centerRetreatPath(Pose2d start, boolean red) {
        double heading = red ? 0 : 180;
        return List.of(new PathPoint(start.getX(), start.getY(), heading, CENTER_MAX_SPEED_MPS),
                new PathPoint(start.getX() + (red ? CENTER_RETREAT_M : -CENTER_RETREAT_M),
                        start.getY(), heading, CENTER_MAX_SPEED_MPS));
    }

    static boolean centerVisionStop(double progressM, double elapsedS, boolean freshFix) {
        // Even an immediate pose correction must not accept a fix from before this retreat.
        return freshFix && Double.isFinite(progressM) && Double.isFinite(elapsedS)
                && progressM >= .4 && elapsedS >= .4 / CENTER_MAX_SPEED_MPS;
    }

    /** Tuck, retreat straight toward our wall, then use the ordinary aimed-shot readiness gates. */
    public static CatalystCommand centerBackAndShoot(AutoContext ctx, BooleanSupplier freshFix) {
        configureField();
        PathFollower[] follower = new PathFollower[1];
        PathMotionGuard[] motionGuard = new PathMotionGuard[1];
        boolean navigationGuarded = ctx.navigationPose() != null || ctx.navigationUsable() != null;
        double[] beganAndLast = new double[2];
        boolean[] arrived = {false};
        boolean[] valid = {true};
        BooleanSupplier tucked = () -> ctx.intakeStowed() != null
                && ctx.intakeStowed().getAsBoolean();
        CatalystCommand retreat = ctx.drive().run(() -> {
            double now = org.wpilib.system.Timer.getTimestamp();
            Pose2d pose = ctx.navigationPose() == null ? ctx.drive().getPose() : ctx.navigationPose().get();
            if (navigationGuarded) {
                boolean usable = ctx.navigationUsable() == null || ctx.navigationUsable().getAsBoolean();
                var motion = motionGuard[0].update(now, pose, usable);
                CatalystLog.log("Numbers/Auto/NavigationMotion", motion.name());
                CatalystLog.log("Numbers/Auto/NavigationMotionWhy", motionGuard[0].reason());
                if (motion == PathMotionGuard.Decision.HOLD || motion == PathMotionGuard.Decision.BLOCKED) {
                    follower[0].pauseMotion();
                    arrived[0] = false;
                    valid[0] = false;
                    beganAndLast[1] = now;
                    if (ctx.movingAim() != null) ctx.movingAim().end();
                    ctx.robotManager().idleRequest();
                    ctx.robotManager().warmupScoreRequest();
                    ctx.drive().driveFieldAbsolute(0, 0, 0);
                    return;
                }
                if (motion == PathMotionGuard.Decision.RESUME) valid[0] = true;
            }
            if (arrived[0]) {
                // Latch a momentary accepted fix until the command coroutine observes completion.
                ctx.drive().driveFieldAbsolute(0, 0, 0);
                return;
            }
            if (pose == null || !Double.isFinite(pose.getX()) || !Double.isFinite(pose.getY())
                    || !Double.isFinite(pose.getRotation().getRadians())) {
                valid[0] = false;
                arrived[0] = true;
                ctx.drive().driveFieldAbsolute(0, 0, 0);
                return;
            }
            var out = follower[0].update(pose.getX(), pose.getY(), pose.getRotation().getDegrees(),
                    Math.clamp(now - beganAndLast[1], .001, .05));
            if (navigationGuarded) motionGuard[0].projected(pose, out.progressM());
            beganAndLast[1] = now;
            double speed = Math.hypot(out.vx(), out.vy());
            double scale = speed > CENTER_MAX_SPEED_MPS ? CENTER_MAX_SPEED_MPS / speed : 1;
            double error = Math.IEEEremainder(
                    Math.toRadians(out.headingDeg()) - pose.getRotation().getRadians(), 2 * Math.PI);
            arrived[0] = out.arrived() || centerVisionStop(out.progressM(), now - beganAndLast[0],
                    freshFix != null && freshFix.getAsBoolean());
            ctx.drive().driveFieldAbsolute(arrived[0] ? 0 : out.vx() * scale,
                    arrived[0] ? 0 : out.vy() * scale,
                    arrived[0] ? 0 : Math.clamp(PATH_HEADING_KP * error,
                            -PATH_MAX_TURN_RADPS, PATH_MAX_TURN_RADPS));
        }).beforeStarting(() -> {
            Pose2d start = ctx.navigationPose() == null ? ctx.drive().getPose() : ctx.navigationPose().get();
            if (start == null || !Double.isFinite(start.getX()) || !Double.isFinite(start.getY())
                    || !Double.isFinite(start.getRotation().getRadians())) start = ctx.drive().getPose();
            var points = centerRetreatPath(start, ctx.red().getAsBoolean());
            follower[0] = new PathFollower(points, PathFollower.Limits.DEFAULT);
            motionGuard[0] = new PathMotionGuard(points);
            beganAndLast[0] = beganAndLast[1] = org.wpilib.system.Timer.getTimestamp();
            arrived[0] = false;
            valid[0] = true;
        }).untilTrue(() -> arrived[0]).withTimeout(CENTER_DRIVE_TIMEOUT_S)
                .finallyDo(() -> ctx.drive().driveFieldAbsolute(0, 0, 0));

        CatalystCommand shot = ctx.aimedShot() != null
                ? ctx.aimedShot().shoot(AUTO_DEADLINE_S, AUTO_DEADLINE_S)
                : Commands.waitSeconds(AUTO_DEADLINE_S);
        return Commands.sequence(
                Commands.runOnce(() -> {
                    ctx.drive().driveFieldAbsolute(0, 0, 0);
                    ctx.robotManager().stopIntake();
                    ctx.robotManager().stopEject();
                    ctx.robotManager().idleRequest();
                    ctx.robotManager().stowDeployRequest();
                }),
                Commands.waitUntil(tucked).withTimeout(CENTER_STOW_TIMEOUT_S),
                Commands.either(Commands.sequence(
                        Commands.runOnce(ctx.robotManager()::warmupScoreRequest),
                        retreat,
                        Commands.runOnce(() -> ctx.drive().driveFieldAbsolute(0, 0, 0)),
                        Commands.either(Commands.sequence(
                                Commands.runOnce(requestAction(RobotRequest.PREPARE_SCORE,
                                        ctx.robotManager())), shot), Commands.none(), () -> valid[0])),
                        Commands.none(), tucked))
                .withTimeout(AUTO_DEADLINE_S)
                .finallyDo(() -> {
                    if (ctx.movingAim() != null) ctx.movingAim().end();
                    ctx.drive().driveFieldAbsolute(0, 0, 0);
                    ctx.robotManager().stopIntake();
                    ctx.robotManager().stopEject();
                    ctx.robotManager().idleRequest();
                }).withName("Center back-and-shoot");
    }
    /**
     * Reserve trench departure, the deep strip and U, bump return and a stationary final volley.
     * The route sims measure that cycle at 9.5 s with the 8.00 strip and its curved lane entry. A
     * first volley ends when the hopper is empty (~2 s of feeding in CAMIS Q17), well before this
     * admission limit. The 19.8 s deadline bounds the final volley.
     */
    static final double SWEEP_2_RESERVE_S = 10.5;
    private static final double SWEEP_2_LATEST_START_S = AUTO_DEADLINE_S - SWEEP_2_RESERVE_S;

    private static final double TRENCH_SPEED = 4.0;
    private static final double SWEEP_SPEED = 3.6;
    /** Preserve shallow turn-in bounds at the centre line; accelerate only once sweeping inward. */
    private static final double SHALLOW_ENTRY_SPEED = 2.6;
    /** Keep momentum through the ramp with the existing 70 A auto travel supply allowance. */
    static final double BUMP_SPEED = 3.4;

    /** Plan moving-shot legs at the requested half-speed scoring limit; other legs are unchanged. */
    private static final double SHOOTING_SPEED = frc.robot.aiming.ShotAim.SCORE_SPEED_CAP_MPS;

    /**
     * How far out a sweep goes and the angle it comes back at.
     *
     * @param farX the furthest point from our wall, where the sweep back toward the hub begins
     * @param intakeDeg the heading the sweep is driven at, intake leading: toward our hub, but more
     *     across the field than at it, so the sweep runs through the Fuel rather than out of its side
     * @param lengthM how far the sweep runs
     */
    record Sweep(double farX, double intakeDeg, double lengthM) {
        /**
         * Our side of the centre line throughout. Keep the mouth square across the field instead of
         * pointing it 15 degrees back out of the Fuel: that places its center about 22 cm farther
         * into the Fuel with only 6 cm more chassis reach, and the whole strip stays at that depth.
         * The full-footprint tests retain the center-line exclusion, including turn-in overshoot.
         */
        static final Sweep SHALLOW = new Sweep(7.58, -90, 1.80);

        /**
         * Square centerward mouth. A 7.55 line (CAMIS Q12) met other robots at the center and lost
         * the auto; 7.35 is the depth that crossed and scored both volleys in Q6.
         */
        static final Sweep DEEP = new Sweep(7.35, -90, 2.00);

        /**
         * The second pass: 0.65 m further in than the first, over the centre line (allowed at this
         * event), through Fuel the first pass never reaches; its strip ends in the U. The follower
         * carries ~12 cm past the line, leaving ~0.2 m to an opponent sweeping its own 7.35 line.
         */
        static final Sweep SECOND_DEEP = new Sweep(8.00, -90, 1.45);

        /** Where a sweep that begins at {@code startY} ends. */
        PathPoint end(double startY) {
            double h = Math.toRadians(intakeDeg);
            return new PathPoint(farX + lengthM * Math.cos(h), startY + lengthM * Math.sin(h), intakeDeg, SWEEP_SPEED);
        }

        /** Hold the turn-in cap until the chassis has actually moved inward past the far corner. */
        PathPoint settledIntoSweep(double startY) {
            double h = Math.toRadians(intakeDeg);
            return new PathPoint(farX + .50 * Math.cos(h), startY + .50 * Math.sin(h),
                    intakeDeg, SHALLOW_ENTRY_SPEED);
        }

        /**
         * Out across the top of the Fuel and back through it: the point where the turn must be done,
         * the far point, and the sweep's end. The turn is done by x 7.6, 0.67 m short of the centre line.
         */
        List<PathPoint> outAndBack(double startY) {
            List<PathPoint> approach = List.of(
                    // The first turn approaches the centre-line exclusion boundary. Unlike the
                    // other open transitions, it needs room to shed speed before the Fuel sweep.
                    new PathPoint(Math.min(farX - 0.55, 7.30), startY + 0.40, intakeDeg,
                            farX <= SHALLOW.farX ? 2.2 : SHALLOW_ENTRY_SPEED)
                            .gated(BUMP_GATE_M),
                    // The hub-side strip has little spare X footprint at this 90-degree turn.
                    // Shed outward velocity before the far corner instead of moving the corridor.
                    new PathPoint(farX, startY, intakeDeg, farX <= DEEP.farX ? 2.2 : SHALLOW_ENTRY_SPEED));
            // The deep turn also reverses the translation direction sharply. Higher approach
            // speed overshoots its heading gate and loses time reacquiring the entry plane.
            // Accelerate only after half a metre of the actual inward collection strip.
            return joined(approach, List.of(settledIntoSweep(startY), end(startY)));
        }
    }

    /** Where each sweep begins, across the field: the second further toward the field's middle (y 4.03). */
    private static final double SWEEP_1_START_Y = 6.85;
    private static final double SWEEP_2_START_Y = 6.35;

    private static final Pose2d SWEEP_LEFT_START = new Pose2d(START_X, TRENCH_Y, Rotation2d.fromDegrees(-90));
    private static final Pose2d SWEEP_RIGHT_START =
            new Pose2d(START_X, RebuiltField.FIELD_WIDTH_Y - TRENCH_Y, Rotation2d.fromDegrees(90));

    private static List<PathPoint> joined(List<PathPoint> lead, List<PathPoint> rest) {
        List<PathPoint> all = new ArrayList<>(lead);
        all.addAll(rest);
        return List.copyOf(all);
    }

    /** The first pass out: through the trench as it was set down, turn toward the hub, and sweep. */
    static List<PathPoint> trenchBumpLeftSweep1(Sweep sweep) {
        return joined(List.of(
                new PathPoint(START_X, TRENCH_Y, -90, TRENCH_SPEED),
                new PathPoint(TRENCH_EXIT_X, TRENCH_Y, -90, TRENCH_SPEED)),
                sweep.outAndBack(SWEEP_1_START_Y));
    }

    /** The point of that path where the intake comes out: clear of the trench. */
    private static final int INTAKE_OUT_AT_SWEEP_1 = 1;

    /**
     * Return over the bump with the collection heading and intake still deployed. The entry gate
     * corrects position in the lane without waiting for a turn or a carriage retraction.
     */
    static List<PathPoint> trenchBumpLeftReturn(Sweep sweep, double sweepStartY) {
        PathPoint end = sweep.end(sweepStartY);
        double heading = sweep.intakeDeg();
        return List.of(
                end,
                // Curve into the gate already on the lane and heading home: straight from the strip's
                // end the robot reached x 6.45 11-16 cm off the lane, missed the gate and came back.
                // At 2.6 m/s through the curve it still drifted 8 cm north and backed up for a run-up.
                new PathPoint(7.05, 5.25, heading, 2.2),
                new PathPoint(6.75, 5.44, heading, 2.2),
                new PathPoint(6.45, BUMP_Y, heading, BUMP_SPEED).gated(TRENCH_GATE_M),
                new PathPoint(6.15, BUMP_Y, heading, BUMP_SPEED),
                new PathPoint(3.55, BUMP_Y, heading, BUMP_SPEED),
                // Hold collection yaw across the ramp. The physical controller checks the full
                // deployed envelope and level IMU before handing yaw/feeding to the shot.
                new PathPoint(3.35, BUMP_Y, heading, BUMP_SPEED),
                // The shot's speed cap starts here, not at 3.35: CAMIS Q17 and Q22 crawled the last
                // 1.25 m at 0.75 m/s for ~2 s and never fired on the move. Turn to the hub on the way.
                new PathPoint(SHOT_APPROACH_X, BUMP_Y, SHOT_START_DEG, SHOT_APPROACH_SPEED),
                new PathPoint(BUMP_OFF_X, BUMP_Y, SHOT_START_DEG, BUMP_SPEED));
    }

    /** Where the first return's shooting stretch (and its speed cap) begins, and how fast it arrives there. */
    private static final double SHOT_APPROACH_X = 2.70;
    private static final double SHOT_APPROACH_SPEED = 1.5;

    /** Second return: cross at the first pass's working stance, then turn after physical clearance. */
    static List<PathPoint> trenchBumpLeftSecondReturn(Sweep sweep) {
        double stopX = SECOND_SHOT_STOP_X;
        // Match the successful first crossing's sideways stance. Rotating the deployed intake
        // toward shot yaw here widened its footprint and stopped the real second return at the ramp.
        double heading = sweep.intakeDeg();
        List<PathPoint> back = new ArrayList<>(List.of(secondCollectionTurn(sweep).getLast()));
        // Up the U's hub-side arm and round a quarter turn into the lane, arriving at the entry gate
        // already heading home: a sharp corner there carried the robot off the lane and back.
        double radius = laneTurnRadius(sweep);
        double centerY = BUMP_Y - radius;
        for (int i = 1; i <= 5; i++) {
            double phi = Math.PI / 2 * i / 6.0;
            back.add(new PathPoint(SECOND_LANE_GATE_X + radius * Math.cos(phi), centerY + radius * Math.sin(phi),
                    heading, SECOND_U_SPEED));
        }
        back.addAll(List.of(
                new PathPoint(SECOND_LANE_GATE_X, BUMP_Y, heading, BUMP_SPEED).gated(TRENCH_GATE_M),
                new PathPoint(6.15, BUMP_Y, heading, BUMP_SPEED),
                new PathPoint(3.55, BUMP_Y, heading, BUMP_SPEED),
                new PathPoint(3.35, BUMP_Y, heading, BUMP_SPEED),
                // This remains beyond the conservative full-deployed-body clearance (~3.25 m).
                new PathPoint(stopX, BUMP_Y, SHOT_START_DEG, BUMP_SPEED)));
        return List.copyOf(back);
    }

    /** The second return's bump-entry gate: 1.2 m of straight lane before the ramp. */
    private static final double SECOND_LANE_GATE_X = 6.40;

    /** The quarter turn from the U's arm into the lane, centred level with the strip's end. */
    private static double laneTurnRadius(Sweep sweep) {
        return BUMP_Y - (SWEEP_2_START_Y - sweep.lengthM());
    }

    /** The U spans the strip and the lane turn's start: (8.00 - 6.96) / 2 for the second pass. */
    private static double uRadius(Sweep sweep) {
        return (sweep.farX() - SECOND_LANE_GATE_X - laneTurnRadius(sweep)) / 2;
    }

    /**
     * The second pass's U: its radius (0.52 m), and its speed. The bottom (y 4.38) curves toward the
     * middle of the field (4.03). At 2.0 m/s the U asks 7.7 m/s^2 sideways and the lane turn 7.1;
     * the old 0.9 m U at 2.6 asked 7.5.
     */
    static final double SECOND_U_RADIUS_M = uRadius(Sweep.SECOND_DEEP);
    private static final double SECOND_U_SPEED = 2.0;

    /**
     * Down the strip and round the U: twelve segments of a clockwise half-circle from the strip's
     * end, through its bottom toward the field's middle, and up its hub-side arm. The intake leads
     * the strip and swings round to lead the bottom, then back to the crossing stance for the return.
     */
    private static List<PathPoint> secondCollectionTurn(Sweep sweep) {
        double radius = uRadius(sweep);
        double centerX = sweep.farX() - radius;
        double centerY = SWEEP_2_START_Y - sweep.lengthM();
        List<PathPoint> curve = new ArrayList<>();
        // Collect most of the strip at speed, then slow for the U.
        curve.add(new PathPoint(sweep.farX(), centerY + .50, sweep.intakeDeg(), 3.0));
        curve.add(new PathPoint(sweep.farX(), centerY, sweep.intakeDeg(), SECOND_U_SPEED));
        for (int i = 1; i <= 12; i++) {
            double t = i / 12.0;
            double phi = -Math.PI * t;
            // Hold the strip's heading until the whole outline is back on our side of the centre
            // line (t .4, centre x 7.65), then swing the intake round toward the U's west arm.
            double swing = Math.clamp((t - .4) / .6, 0, 1);
            double heading = normalizeDegrees(sweep.intakeDeg() - 90 * Math.sin(Math.PI * swing));
            // Set the shared endpoint exactly, so the continuous runtime handoff retains
            // identical position/heading rather than depending on sin/cos roundoff.
            curve.add(i == 12
                    ? new PathPoint(centerX - radius, centerY, sweep.intakeDeg(), SECOND_U_SPEED)
                    : new PathPoint(centerX + radius * Math.cos(phi),
                            centerY + radius * Math.sin(phi), heading, SECOND_U_SPEED));
        }
        return List.copyOf(curve);
    }

    /**
     * A stationary shot marker for the preview's existing path slots. Both ends are the clear
     * return endpoint; no crawl toward the trench is scheduled. The aimed finish owns shooting.
     */
    static List<PathPoint> trenchBumpLeftShootingLeg() {
        return List.of(
                new PathPoint(BUMP_OFF_X, BUMP_Y, SHOT_START_DEG, SHOOTING_SPEED),
                new PathPoint(TRENCH_MOUTH_X, TRENCH_MOUTH_Y, SHOT_START_DEG, SHOOTING_SPEED));
    }

    /**
     * The second departure: back through the trench tucked, then out past the first pass's strip,
     * across the centre line, and down a strip of its own into the U.
     */
    static List<PathPoint> trenchBumpLeftSweep2(Sweep sweep) {
        return joined(List.of(
                new PathPoint(TRENCH_MOUTH_X, TRENCH_MOUTH_Y, SHOT_START_DEG, TRENCH_SPEED),
                // Complete the lateral approach well behind the barrier before accelerating through
                // the opening. The extra .70 m straight lead-in prevents the diagonal clipping its post.
                // At 2.2 m/s the follower carried ~.22 m past the lane and put a corner beyond the
                // field wall in simulation; 1.6 m/s keeps it ~.13 m inside and arrives sooner overall.
                new PathPoint(2.60, TRENCH_Y, -90, 1.6),
                // Full-tuck and heading checks remain at the original home-side entry gate.
                new PathPoint(3.30, TRENCH_Y, -90, TRENCH_SPEED).gated(TRENCH_GATE_M),
                new PathPoint(TRENCH_EXIT_X, TRENCH_Y, -90, TRENCH_SPEED),
                // Past the first strip, then a gradual turn down: a single corner at 2.4 m/s carried
                // the robot 13 cm past the strip's line in the route sims.
                new PathPoint(sweep.farX() - .60, 7.30, -90, 2.6),
                new PathPoint(sweep.farX() - .20, 7.05, -90, 2.4),
                new PathPoint(sweep.farX(), 6.75, -90, 2.2),
                // Align at the top of the strip, entered southward: the U comes back west past the
                // corner above, and a gate there would rearm when its arm crossed that plane.
                new PathPoint(sweep.farX(), SWEEP_2_START_Y, -90, 2.8).gated(BUMP_GATE_M)), secondCollectionTurn(sweep));
    }

    private static final int INTAKE_OUT_AT_SWEEP_2 = 3;

    /**
     * Back over the bump with the intake out, retaining the shot heading through the crossing.
     * Collection starts at departure; there is no turn-to-face-bump or retract/extend handshake.
     */
    static List<PathPoint> trenchBumpLeftSweep2OverBump(Sweep sweep) {
        return List.of(
                new PathPoint(TRENCH_MOUTH_X, TRENCH_MOUTH_Y, SHOT_START_DEG, BUMP_SPEED),
                // Position alignment only for this open crossing; preserve the previous shot yaw.
                new PathPoint(2.90, BUMP_Y, SHOT_START_DEG, BUMP_SPEED).gated(TRENCH_GATE_M),
                new PathPoint(6.15, BUMP_Y, SHOT_START_DEG, BUMP_SPEED),
                // Rise above the strip while safely clear of the ramp. Approaching the Fuel
                // from above removes the old near-reversal and its centerward overshoot.
                new PathPoint(6.30, 6.95, SHOT_START_DEG, 2.2),
                // The incoming diagonal and collection strip cross this entry plane in the same
                // direction, so the subsequent descent cannot rearm its heading/position gate.
                new PathPoint(sweep.farX() - .40, 6.45, sweep.intakeDeg(), 2.2).gated(BUMP_GATE_M),
                new PathPoint(sweep.farX(), SWEEP_2_START_Y, sweep.intakeDeg(), 2.2),
                new PathPoint(sweep.settledIntoSweep(SWEEP_2_START_Y).x(),
                        sweep.settledIntoSweep(SWEEP_2_START_Y).y(), sweep.intakeDeg(), 2.2),
                sweep.end(SWEEP_2_START_Y));
    }

    private static final int INTAKE_OUT_AT_SWEEP_2_OVER_BUMP = 0;

    static List<PathPoint> mirrored(List<PathPoint> left) {
        return left.stream().map(PathPoint::mirroredAcrossField).toList();
    }

    /** Deployment markers: initial trench and both identical second-trench localization branches. */
    static int[] trenchBumpIntakeOutAt() {
        return new int[] {INTAKE_OUT_AT_SWEEP_1, INTAKE_OUT_AT_SWEEP_2, INTAKE_OUT_AT_SWEEP_2};
    }

    /**
     * Every path of a sweep routine in the order it is driven - out, back over the bump, the moving
     * shot, and the same again - and last the second pass's other way out. {@code right} for the outpost
     * side, {@code deep} for the sweep over the centre line.
     */
    static List<List<PathPoint>> trenchBumpPaths(boolean right, boolean deep) {
        Sweep sweep = deep ? Sweep.DEEP : Sweep.SHALLOW;
        // Either first pass is followed by the same deep second pass.
        return sweepPaths(right, sweep, Sweep.SECOND_DEEP);
    }

    /** Compatibility alias for the deep two-pass collection paths, now closer to midfield. */
    static List<List<PathPoint>> undercutPaths(boolean right) {
        return trenchBumpPaths(right, true);
    }

    private static List<List<PathPoint>> sweepPaths(boolean right, Sweep sweep, Sweep secondSweep) {
        // The second pass is a different line from the first: deeper, over the centre line, with a
        // shorter strip that ends in a U, so both passes and two volleys fit the 19.8 s deadline.
        var secondOut = trenchBumpLeftSweep2(secondSweep);
        var secondBack = trenchBumpLeftSecondReturn(secondSweep);
        var secondStop = secondBack.getLast();
        var secondShot = List.of(secondStop, secondStop);
        List<List<PathPoint>> left = List.of(
                trenchBumpLeftSweep1(sweep), trenchBumpLeftReturn(sweep, SWEEP_1_START_Y), trenchBumpLeftShootingLeg(),
                secondOut, secondBack, secondShot, secondOut);
        return right ? left.stream().map(AutoRoutines::mirrored).toList() : left;
    }

    private static final double PATH_TIMEOUT_S = 7.0;

    /** Set by a routine's {@link RoutineStep.Glide}: the drivetrain may coast until teleop. */
    private static final java.util.concurrent.atomic.AtomicBoolean GLIDE =
            new java.util.concurrent.atomic.AtomicBoolean();

    /** Whether the running (or just-ended) auto asked to glide into teleop. */
    public static boolean glideRequested() {
        return GLIDE.get();
    }

    /** Teleop has the robot: no glide. */
    public static void endGlide() {
        GLIDE.set(false);
    }

    /** No drive request at all: the modules go neutral, and coast when the glide has set coast. */
    private static void release(SwerveSubsystem drive) {
        drive.getDrivetrain().setControl(new com.ctre.phoenix6.swerve.SwerveRequest.Idle());
    }

    /**
     * Where the last bump return was sent to stop (field, blue origin), for its volley to close on
     * once the cameras correct the pose; null after any other leg.
     */
    private static final java.util.concurrent.atomic.AtomicReference<org.wpilib.math.geometry.Translation2d>
            VOLLEY_TARGET = new java.util.concurrent.atomic.AtomicReference<>();

    private static final java.util.concurrent.atomic.AtomicBoolean BUMP_ENGAGED =
            new java.util.concurrent.atomic.AtomicBoolean();

    /**
     * True while an auto bump crossing is committed and not yet clear. Numbers holds camera fixes
     * then: in CAMIS Q12 a fix 15 cm sideways at the ramp base pushed the pose off the bump lane.
     */
    public static boolean bumpEngaged() {
        return BUMP_ENGAGED.get();
    }

    /** Timestamp the running routine started, NaN outside a routine. */
    private static volatile double routineStartedAt = Double.NaN;

    /**
     * Seconds of auto a bump crossing needs (0.6 s run-up plus the climb). With less left, the
     * routine holds on flat ground instead: in the Trench Red Right sim the 19.8 s deadline caught a
     * late second return 0.5 m short of the ramp, and teleop must never start high-centered.
     */
    static final double MIN_CROSSING_SECONDS = 1.5;

    static boolean crossingFits(double startedAt, double now) {
        return !Double.isFinite(startedAt) || remainingAutoSeconds(startedAt, now) >= MIN_CROSSING_SECONDS;
    }

    /**
     * The moving leg may spend its whole time waiting for readiness. Give the stopped volley a
     * meaningful finish window whether or not the camera is fresh; all normal shot gates still apply.
     */
    private static final double BLIND_SHOT_SHORTEST_S = 0.6;
    private static final double BLIND_SHOT_LONGEST_S = 1.1;
    static final double FIRST_VOLLEY_MIN_S = 1.5;
    private static final double FIRST_VOLLEY_MAX_S = 4.0;
    // Ending the volley command and admitting the next cycle took ~.2 s in the full-auto sims;
    // at .1 the Red Right sim missed its 8.8 s second-pass admission by .1 s.
    private static final double FIRST_VOLLEY_HANDOFF_S = .3;
    /**
     * The Dolphin buddy 2-sweep leaves its first shooting spot this much sooner, for the Robodolphins
     * (2026-11-01). Carried by its first volley's maxSeconds, FIRST_VOLLEY_MAX_S less this.
     */
    static final double DOLPHIN_EARLY_LEAVE_S = .6;

    /** A sweep's first volley, plain or Dolphin: the shorter maximum is how much sooner it leaves. */
    private static boolean isFirstVolley(RoutineStep.AimedShot shot) {
        return Math.abs(shot.minSeconds() - FIRST_VOLLEY_MIN_S) < 1e-9 && !shot.useRemainingAutoTime()
                && (Math.abs(shot.maxSeconds() - FIRST_VOLLEY_MAX_S) < 1e-9
                        || Math.abs(shot.maxSeconds() - (FIRST_VOLLEY_MAX_S - DOLPHIN_EARLY_LEAVE_S)) < 1e-9);
    }

    /** Maximum stationary finish reserve, shared with the routine's offline timing check. */
    static double trenchBumpShotFinishSeconds() {
        return BLIND_SHOT_LONGEST_S;
    }

    static double trenchBumpShotFinishSeconds(int cycle, boolean deep) {
        // The real return owns the moving volley; this short finish preserves feed continuity.
        // First finish is an upper bound, clamped at its actual start to preserve admission.
        return cycle == 0 ? FIRST_VOLLEY_MAX_S : BLIND_SHOT_LONGEST_S;
    }

    /** Spend spare time before a feasible second cycle, or finish the first volley when none fits. */
    static double firstVolleyFinishSeconds(double elapsedSeconds) {
        if (!Double.isFinite(elapsedSeconds) || elapsedSeconds < 0) return FIRST_VOLLEY_MIN_S;
        double spare = SWEEP_2_LATEST_START_S - FIRST_VOLLEY_HANDOFF_S - elapsedSeconds;
        if (spare + 1e-9 < FIRST_VOLLEY_MIN_S) {
            return remainingAutoSeconds(0, elapsedSeconds);
        }
        return Math.max(FIRST_VOLLEY_MIN_S, Math.min(FIRST_VOLLEY_MAX_S,
                spare));
    }

    /**
     * Trench out, sweep back toward the hub, bump in, shoot on the move to the trench's mouth; twice.
     * The second sweep is admitted only with its complete checked reserve still available. Collision
     * delays may still leave one volley; every routine stops and idles by 19.8 seconds.
     */
    static List<RoutineStep> trenchBumpSteps(boolean right, boolean deep) {
        return sweepSteps(trenchBumpPaths(right, deep));
    }

    static List<RoutineStep> undercutSteps(boolean right) {
        return sweepSteps(undercutPaths(right));
    }

    private static List<RoutineStep> sweepSteps(List<List<PathPoint>> p) {
        List<RoutineStep> steps = new ArrayList<>();
        steps.add(new RoutineStep.Request(RobotRequest.HOME_DEPLOY));
        steps.add(new RoutineStep.Request(RobotRequest.HOME_HOOD));
        // It starts in a trench: the intake is asked in, whatever teleop left asked for before this
        // (run after a practice teleop with no restart between, it slid out at the enable).
        steps.add(new RoutineStep.Request(RobotRequest.STOW_INTAKE));
        steps.addAll(sweepCycle("Sweep 1",
                new RoutineStep.DrivePath("Sweep 1 out", p.get(0), PATH_TIMEOUT_S, INTAKE_OUT_AT_SWEEP_1,
                        RobotRequest.START_INTAKE),
                p.get(1), p.get(2), PowerState.AUTO_FIRST_SEGMENT,
                trenchBumpShotFinishSeconds(0, false), false));
        // Retract while driving the approach; the existing trench gate requires a confirmed tuck.
        List<RoutineStep> second = new ArrayList<>();
        second.add(new RoutineStep.Request(RobotRequest.STOW_INTAKE));
        second.addAll(sweepCycle("Sweep 2",
                new RoutineStep.DrivePathEither(
                        new RoutineStep.DrivePath("Sweep 2 out through trench", p.get(3), PATH_TIMEOUT_S,
                                INTAKE_OUT_AT_SWEEP_2, RobotRequest.START_INTAKE),
                        new RoutineStep.DrivePath("Sweep 2 out through trench", p.get(6), PATH_TIMEOUT_S,
                                INTAKE_OUT_AT_SWEEP_2, RobotRequest.START_INTAKE)),
                p.get(4), p.get(5), PowerState.AUTO_FIRST_SEGMENT, BLIND_SHOT_LONGEST_S, true));
        steps.add(new RoutineStep.OnlyIfBefore(SWEEP_2_LATEST_START_S, List.copyOf(second)));
        return List.copyOf(steps);
    }

    /** The deep 2-sweep, leaving its first shooting spot {@value #DOLPHIN_EARLY_LEAVE_S} s sooner. */
    static List<RoutineStep> dolphinSteps(boolean right) {
        List<RoutineStep> steps = new ArrayList<>(trenchBumpSteps(right, true));
        int first = adaptiveFirstVolleyIndex(steps);
        RoutineStep.AimedShot sooner = new RoutineStep.AimedShot(FIRST_VOLLEY_MIN_S,
                FIRST_VOLLEY_MAX_S - DOLPHIN_EARLY_LEAVE_S);
        steps.set(first, new RoutineStep.AimedShotEither(sooner, sooner));
        return List.copyOf(steps);
    }

    public static CatalystCommand dolphin(AutoContext ctx, boolean right, String label) {
        configureField();
        return toCommand(dolphinSteps(right), ctx).withName(label);
    }

    /** Current first collection and moving return, without a second cycle or its admission wait. */
    static List<RoutineStep> onePassSteps(boolean right, boolean deep) {
        List<RoutineStep> steps = new ArrayList<>(trenchBumpSteps(right, deep));
        steps.remove(steps.size() - 1); // OnlyIfBefore owns the entire second pass.
        for (int i = 0; i < steps.size(); i++) {
            if (steps.get(i) instanceof RoutineStep.AimedShotEither) {
                RoutineStep.AimedShot finish = new RoutineStep.AimedShot(SHOT_MIN_S, SHOT_MAX_S);
                steps.set(i, new RoutineStep.AimedShotEither(finish, finish));
            }
        }
        return List.copyOf(steps);
    }

    // ============================================================================================
    // Trench preload, one pass (planned with 5199 and 9408, 2026-11-01)
    // ============================================================================================

    /**
     * Set down square at the trench, alliance side of it: the outer bumper on the starting line
     * (x 3.978 - 0.451), centred in the trench lane, front to the guardrail and the shooter facing the
     * field. Outside the trench zone (x 3.69-5.57) the hood may rise, so the preload can be shot here.
     */
    public static final double PRELOAD_START_X = 3.527;
    static final double PRELOAD_LANE_Y = 7.42;
    static final double PRELOAD_START_DEG = 90;
    private static final Pose2d PRELOAD_LEFT_START =
            new Pose2d(PRELOAD_START_X, PRELOAD_LANE_Y, Rotation2d.fromDegrees(PRELOAD_START_DEG));
    private static final Pose2d PRELOAD_RIGHT_START = new Pose2d(PRELOAD_START_X,
            RebuiltField.FIELD_WIDTH_Y - PRELOAD_LANE_Y, Rotation2d.fromDegrees(-PRELOAD_START_DEG));

    /** The preload: fire as soon as the shooter is on the hub, done when the hopper is clear. */
    static final double PRELOAD_MIN_S = .8;
    static final double PRELOAD_MAX_S = 3.0;

    /** The one pass's strip: the second pass's 8.00 line, its U and lane turn. */
    private static final Sweep PRELOAD_PASS = Sweep.SECOND_DEEP;
    /**
     * Where the swing to the strip happens: 0.22 m off the trench lane, so the robot's corner clears
     * the guardrail while it turns (from the lane it reaches 8.04 of the field's 8.07), and the
     * quarter turn from there down into the strip.
     */
    static final double PRELOAD_SWING_Y = 7.20;
    static final double PRELOAD_TOP_TURN_RADIUS_M = .75;

    /** The second shot: nearer the middle of our alliance zone than the bump-lane stop, 2.35 m from the hub. */
    public static final double CENTRAL_SHOT_X = 2.30;
    public static final double CENTRAL_SHOT_Y = 4.35;

    /**
     * The partner's clock (2026-11-01, run with us on our side): shooting from about our central shot
     * from 5 s, out through our trench from 9 s, back over our bump at 14 s and on to that same shot.
     * Our return holds on the far side of the bump until {@value #PRELOAD_RETURN_AT_S} s, so it comes
     * off the bump after the partner has gone up to the trench, and the volley is over by
     * {@value #PRELOAD_LEAVE_SHOT_BY_S} s, so the shot spot is clear before the partner is back over the bump.
     */
    static final double PRELOAD_RETURN_AT_S = 8.0;
    static final double PRELOAD_LEAVE_SHOT_BY_S = 13.0;

    /** The end: the field's centre, level with the hub. */
    public static final double PRELOAD_END_X = RebuiltField.FIELD_LENGTH_X / 2;
    public static final double PRELOAD_END_Y = RebuiltField.FIELD_WIDTH_Y / 2;

    /** The rear-facing shot heading at a blue-frame point, deg: the shooter at the hub's centre. */
    static double shotHeadingDeg(double x, double y) {
        double hubX = RebuiltField.BLUE_HUB_CENTER.getX(), hubY = RebuiltField.BLUE_HUB_CENTER.getY();
        return normalizeDegrees(Math.toDegrees(Math.atan2(hubY - y, hubX - x)) + 180);
    }

    /**
     * Out through the trench square, then a quarter turn into the strip with the intake swinging round
     * from the guardrail to lead it, down the strip and round the U. Ends on the U's hub-side arm.
     */
    static List<PathPoint> preloadLeftOut() {
        double r = PRELOAD_TOP_TURN_RADIUS_M;
        double farX = PRELOAD_PASS.farX();
        double centerX = farX - r, centerY = PRELOAD_SWING_Y - r;
        List<PathPoint> out = new ArrayList<>(List.of(
                new PathPoint(PRELOAD_START_X, PRELOAD_LANE_Y, PRELOAD_START_DEG, 1.6),
                // Square and tucked before the trench arm at x 4.03.
                new PathPoint(3.70, PRELOAD_LANE_Y, PRELOAD_START_DEG, TRENCH_SPEED).gated(TRENCH_GATE_M),
                new PathPoint(TRENCH_EXIT_X, PRELOAD_LANE_Y, PRELOAD_START_DEG, TRENCH_SPEED)));
        // The heading turns 180 degrees clockwise from the trench exit, so the intake swings through
        // the direction of travel: asked for nearly all of it on the drift, the turn runs at its
        // 4.5 rad/s limit (0.7 s) and is square well before any of the robot is over the centre line,
        // where nothing may still be turning with its intake out. Through 120 degrees first, so the
        // half turn can only go clockwise.
        double driftX = TRENCH_EXIT_X + .55;
        out.add(new PathPoint(driftX, PRELOAD_SWING_Y, PRELOAD_START_DEG - 120, 1.8));
        out.add(new PathPoint(centerX, PRELOAD_SWING_Y, PRELOAD_PASS.intakeDeg(), 1.8));
        for (int i = 1; i <= 6; i++) {
            double phi = Math.PI / 2 * (1 - i / 6.0);
            // 2.2 m/s round the 0.75 m turn: 6.5 m/s^2 sideways, without carrying past the strip's line.
            out.add(new PathPoint(centerX + r * Math.cos(phi), centerY + r * Math.sin(phi),
                    PRELOAD_PASS.intakeDeg(), 2.2));
        }
        // Aligned at the top of the strip, entered southward, as the deep second pass is.
        out.add(new PathPoint(farX, SWEEP_2_START_Y, PRELOAD_PASS.intakeDeg(), 3.0).gated(BUMP_GATE_M));
        out.addAll(secondCollectionTurn(PRELOAD_PASS));
        return List.copyOf(out);
    }

    /**
     * The point of that path where the intake comes out: past the trench and turned off the guardrail.
     * At the trench exit the front still faces the guardrail, 0.22 m away, and the intake would reach it.
     */
    static final int PRELOAD_INTAKE_OUT_AT = 4;

    /**
     * Round into the lane, over the bump in the crossing stance, then on to the central shot, turning
     * the shooter onto the hub on the way. No shot on the move: it arrives at full travel speed.
     */
    static List<PathPoint> preloadLeftReturn() {
        List<PathPoint> lane = trenchBumpLeftSecondReturn(PRELOAD_PASS);
        List<PathPoint> back = new ArrayList<>(lane.subList(0, lane.size() - 1)); // through x 3.35
        double heading = shotHeadingDeg(CENTRAL_SHOT_X, CENTRAL_SHOT_Y);
        back.add(new PathPoint(2.85, 5.15, heading, 2.4));
        back.add(new PathPoint(CENTRAL_SHOT_X, CENTRAL_SHOT_Y, heading, BUMP_SPEED));
        return List.copyOf(back);
    }

    /**
     * The long way to the middle: a wide curve back to the trench, through it square with the intake
     * in, and down across the Fuel to the field's centre.
     */
    static List<PathPoint> preloadLeftToCentre() {
        double shot = shotHeadingDeg(CENTRAL_SHOT_X, CENTRAL_SHOT_Y);
        return List.of(
                new PathPoint(CENTRAL_SHOT_X, CENTRAL_SHOT_Y, shot, 2.6),
                new PathPoint(1.80, 5.10, -150, 2.8),
                new PathPoint(1.70, 6.30, -115, 2.8),
                new PathPoint(2.15, 7.15, -95, 2.2),
                // The same slow, square lead-in as the second departure: it keeps the lane off the wall.
                new PathPoint(2.60, PRELOAD_LANE_Y, -90, 1.6),
                new PathPoint(3.30, PRELOAD_LANE_Y, -90, TRENCH_SPEED).gated(TRENCH_GATE_M),
                new PathPoint(TRENCH_EXIT_X, PRELOAD_LANE_Y, -90, TRENCH_SPEED),
                new PathPoint(6.70, 6.95, -90, 3.2),
                new PathPoint(7.60, 5.40, -90, 3.4),
                new PathPoint(PRELOAD_END_X, PRELOAD_END_Y, -90, 3.4));
    }

    static List<List<PathPoint>> preloadPaths(boolean right) {
        List<List<PathPoint>> left = List.of(preloadLeftOut(), preloadLeftReturn(), preloadLeftToCentre());
        return right ? left.stream().map(AutoRoutines::mirrored).toList() : left;
    }

    // ============================================================================================
    // Bump start, one pass (with the same partner, 2026-11-01)
    // ============================================================================================

    /**
     * Set down against the alliance side of the bump: the outer bumper on the starting line, level with
     * the bump lane, square as in the trench. No preload shot: the Fuel rides to the central volley.
     */
    static final double BUMP_START_Y = 5.46;
    private static final Pose2d BUMP_RIGHT_START = new Pose2d(PRELOAD_START_X,
            RebuiltField.FIELD_WIDTH_Y - BUMP_START_Y, Rotation2d.fromDegrees(-PRELOAD_START_DEG));
    /** It waits this long for the partner before it moves: its trench exit then matches the trench preload's. */
    public static final double BUMP_START_LEAVE_AT_S = 2.5;

    /**
     * Up from the bump, round the trench's alliance-side corner (x 3.69) and into the lane square, then
     * the trench preload's own pass. The robot stays at 90 degrees the whole way: no turn near the wall.
     */
    static List<PathPoint> bumpStartLeftOut() {
        List<PathPoint> out = new ArrayList<>(List.of(
                new PathPoint(PRELOAD_START_X, BUMP_START_Y, PRELOAD_START_DEG, 1.6),
                new PathPoint(3.30, 5.85, PRELOAD_START_DEG, 2.0),
                new PathPoint(3.20, 6.20, PRELOAD_START_DEG, 2.0),
                new PathPoint(3.15, 6.75, PRELOAD_START_DEG, 1.8),
                new PathPoint(3.25, 7.20, PRELOAD_START_DEG, 1.6),
                new PathPoint(3.45, 7.40, PRELOAD_START_DEG, 1.6)));
        List<PathPoint> trench = preloadLeftOut();
        out.addAll(trench.subList(1, trench.size()));
        return List.copyOf(out);
    }

    /** The intake comes out where it does on the trench preload's pass, five lead-in points later. */
    static final int BUMP_START_INTAKE_OUT_AT = PRELOAD_INTAKE_OUT_AT + 5;

    static List<List<PathPoint>> bumpStartPaths(boolean right) {
        List<List<PathPoint>> left = List.of(bumpStartLeftOut(), preloadLeftReturn(), preloadLeftToCentre());
        return right ? left.stream().map(AutoRoutines::mirrored).toList() : left;
    }

    /**
     * Preload from the trench, one pass, a second volley nearer the middle of our zone, then through
     * the trench again to the field's centre for teleop. It shoots from the start straight away and
     * keeps to its own lane while partners run theirs.
     */
    static List<RoutineStep> preloadSteps(boolean right) {
        return oneTrenchPassSteps(right, false);
    }

    /** The bump start: the trench preload's routine without the preload shot, after a wait for the partner. */
    static List<RoutineStep> bumpStartSteps(boolean right) {
        return oneTrenchPassSteps(right, true);
    }

    private static List<RoutineStep> oneTrenchPassSteps(boolean right, boolean bumpStart) {
        var p = bumpStart ? bumpStartPaths(right) : preloadPaths(right);
        List<RoutineStep> steps = new ArrayList<>();
        steps.add(new RoutineStep.Request(RobotRequest.HOME_DEPLOY));
        steps.add(new RoutineStep.Request(RobotRequest.HOME_HOOD));
        steps.add(new RoutineStep.Request(RobotRequest.STOW_INTAKE));
        if (bumpStart) {
            steps.add(new RoutineStep.WaitUntil(BUMP_START_LEAVE_AT_S));
        } else {
            steps.add(new RoutineStep.PresetShot(PRELOAD_MIN_S, PRELOAD_MAX_S));
        }
        steps.add(new RoutineStep.Request(RobotRequest.IDLE));
        steps.add(new RoutineStep.Request(RobotRequest.STOW_INTAKE));
        steps.add(new RoutineStep.Power(PowerState.AUTO_FIRST_SEGMENT));
        steps.add(new RoutineStep.DrivePath(bumpStart ? "Bump start out through trench" : "Preload pass out through trench",
                p.get(0), PATH_TIMEOUT_S, bumpStart ? BUMP_START_INTAKE_OUT_AT : PRELOAD_INTAKE_OUT_AT,
                RobotRequest.START_INTAKE));
        // The partner is at the central shot until 9 s and then crosses our way to the trench.
        steps.add(new RoutineStep.WaitUntil(PRELOAD_RETURN_AT_S));
        steps.add(new RoutineStep.Request(RobotRequest.STOP_INTAKE));
        steps.add(new RoutineStep.Request(RobotRequest.WARMUP_SCORE));
        steps.add(new RoutineStep.Power(PowerState.AUTO_FIRST_SEGMENT));
        steps.add(new RoutineStep.DrivePath("Preload pass return to central shot", p.get(1), PATH_TIMEOUT_S)
                .withDeployedBump());
        steps.add(new RoutineStep.Request(RobotRequest.PREPARE_SCORE));
        // The partner is back over the bump at 14 s and makes for this same spot.
        steps.add(new RoutineStep.ShotBy(1.0, PRELOAD_LEAVE_SHOT_BY_S));
        steps.add(new RoutineStep.Request(RobotRequest.IDLE));
        steps.add(new RoutineStep.Request(RobotRequest.STOW_INTAKE));
        // Should auto end on the way, the robot rolls on to the centre rather than braking.
        steps.add(new RoutineStep.Glide());
        steps.add(new RoutineStep.DrivePath("To the centre through the trench", p.get(2), PATH_TIMEOUT_S));
        return List.copyOf(steps);
    }

    public static CatalystCommand trenchPreload(AutoContext ctx, boolean right, String label) {
        configureField();
        return toCommand(preloadSteps(right), ctx).withName(label);
    }

    public static CatalystCommand bumpStart(AutoContext ctx, boolean right, String label) {
        configureField();
        return toCommand(bumpStartSteps(right), ctx).withName(label);
    }

    // ============================================================================================
    // Trench dip, one pass (playoffs with Aluminum Narwhals and Jetstream, 2026-11-01)
    // ============================================================================================

    /**
     * It waits this long at the trench preload's start before it moves: the partners go first. The route
     * sim has it back through the trench at 11.5 s; a pass over the centre line takes 9.1 s round trip.
     */
    public static final double WIDE_DASH_LEAVE_AT_S = 4.25;

    /** The strip: the deep second pass's 8.00 line, its intake to 8.6 and the robot's edge 0.18 m over the centre line. */
    public static final double WIDE_DASH_STRIP_X = 8.00;
    /**
     * Down the Fuel into the cluster at the field's middle (y 4.03): the bowl's foot is level with it,
     * the intake reaching 0.6 m past that. CAMIS (vs Code Orange) stopped at y 5.2 and missed it.
     */
    static final double WIDE_DASH_STRIP_END_Y = 4.50;
    /** The bowl, its return arm at x 7.00. */
    static final double WIDE_DASH_U_RADIUS_M = .50;
    /** The top of the return arm: the intake leads up it and only goes in here, before the trench. */
    static final double WIDE_DASH_ARM_TOP_Y = 6.20;
    static final double WIDE_DASH_RETURN_X = WIDE_DASH_STRIP_X - 2 * WIDE_DASH_U_RADIUS_M;

    /**
     * The shot: just out of the trench zone (x 3.69) toward the hub, 1 m off the guardrail, 3.26 m from
     * the hub. Its footprint stays above y 6.4, clear of the bump lane (y 5.0-5.9) partners use, and the
     * line to the hub passes the trench's barrier on our side of it.
     */
    public static final double WIDE_DASH_SHOT_X = 3.40;
    public static final double WIDE_DASH_SHOT_Y = 7.05;

    /**
     * Set down where the trench preload is, but the other way round: the shooter to the guardrail and
     * the intake to the field, as the drive team places it (CAMIS E1 set it down at -88.5 degrees for a
     * +90 mark, and the auto start turned the heading 180 degrees wrong). That is the strip's heading.
     */
    static final double WIDE_DASH_START_DEG = -PRELOAD_START_DEG;
    private static final Pose2d WIDE_DASH_LEFT_START =
            new Pose2d(PRELOAD_START_X, PRELOAD_LANE_Y, Rotation2d.fromDegrees(WIDE_DASH_START_DEG));
    private static final Pose2d WIDE_DASH_RIGHT_START = new Pose2d(PRELOAD_START_X,
            RebuiltField.FIELD_WIDTH_Y - PRELOAD_LANE_Y, Rotation2d.fromDegrees(-WIDE_DASH_START_DEG));

    /**
     * Out through the trench already at the strip's heading, so no half turn: a quarter turn of path
     * into the strip, down it into the middle cluster and round the bowl of a P, the intake swinging
     * round to lead along the bowl's foot and up its arm. Ends at the top of the arm.
     *
     * <p>The swing waits for the bowl's foot, where the robot's centre is back at x 7.5 and its turning
     * circle (0.75 m, intake out) inside the centre line. In CAMIS (vs Code Orange) the intake went in
     * at the U's foot and came back up the arm trailing: it took nothing on the way back.
     */
    static List<PathPoint> wideDashLeftOut() {
        double r = PRELOAD_TOP_TURN_RADIUS_M;
        double farX = WIDE_DASH_STRIP_X;
        double heading = PRELOAD_PASS.intakeDeg();
        double centerX = farX - r, centerY = PRELOAD_SWING_Y - r;
        List<PathPoint> out = new ArrayList<>(List.of(
                new PathPoint(PRELOAD_START_X, PRELOAD_LANE_Y, heading, 1.6),
                new PathPoint(3.70, PRELOAD_LANE_Y, heading, TRENCH_SPEED).gated(TRENCH_GATE_M),
                new PathPoint(TRENCH_EXIT_X, PRELOAD_LANE_Y, heading, TRENCH_SPEED),
                new PathPoint(TRENCH_EXIT_X + .55, PRELOAD_SWING_Y, heading, 2.4),
                new PathPoint(centerX, PRELOAD_SWING_Y, heading, 2.2)));
        for (int i = 1; i <= 6; i++) {
            double phi = Math.PI / 2 * (1 - i / 6.0);
            out.add(new PathPoint(centerX + r * Math.cos(phi), centerY + r * Math.sin(phi), heading, 2.2));
        }
        out.add(new PathPoint(farX, SWEEP_2_START_Y, heading, 3.0).gated(BUMP_GATE_M));
        // Collect the strip at speed, then slow for the U.
        out.add(new PathPoint(farX, WIDE_DASH_STRIP_END_Y + .50, heading, SWEEP_SPEED));
        out.add(new PathPoint(farX, WIDE_DASH_STRIP_END_Y, heading, SECOND_U_SPEED));
        double ur = WIDE_DASH_U_RADIUS_M, ucx = farX - ur;
        for (int i = 1; i <= 12; i++) {
            double t = i / 12.0;
            double phi = -Math.PI * t;
            // Hold the strip's heading to the foot, then swing clockwise toward the way it is going.
            double swung = normalizeDegrees(heading - 90 * Math.clamp((t - .5) / .5, 0, 1));
            out.add(i == 12
                    ? new PathPoint(WIDE_DASH_RETURN_X, WIDE_DASH_STRIP_END_Y, swung, SECOND_U_SPEED)
                    : new PathPoint(ucx + ur * Math.cos(phi), WIDE_DASH_STRIP_END_Y + ur * Math.sin(phi),
                            swung, SECOND_U_SPEED));
        }
        // Up the arm with the intake leading, square to the guardrail by half way.
        out.add(new PathPoint(WIDE_DASH_RETURN_X, WIDE_DASH_STRIP_END_Y + .40, 135, 2.4));
        out.add(new PathPoint(WIDE_DASH_RETURN_X, WIDE_DASH_STRIP_END_Y + .85, PRELOAD_START_DEG, 3.0));
        out.add(new PathPoint(WIDE_DASH_RETURN_X, WIDE_DASH_ARM_TOP_Y - .40, PRELOAD_START_DEG, 3.0));
        out.add(new PathPoint(WIDE_DASH_RETURN_X, WIDE_DASH_ARM_TOP_Y, PRELOAD_START_DEG, 2.0));
        return List.copyOf(out);
    }

    /** The intake comes out on the drift, the whole robot past the trench (x 5.22) and facing the field. */
    static final int WIDE_DASH_INTAKE_OUT_AT = 3;

    /**
     * From the arm's top with the intake going in, already square to the guardrail: round into the
     * trench lane, through the trench and out to the shot.
     */
    static List<PathPoint> wideDashLeftReturn() {
        double shot = shotHeadingDeg(WIDE_DASH_SHOT_X, WIDE_DASH_SHOT_Y);
        return List.of(
                new PathPoint(WIDE_DASH_RETURN_X, WIDE_DASH_ARM_TOP_Y, PRELOAD_START_DEG, 2.0),
                new PathPoint(6.80, 6.95, PRELOAD_START_DEG, 2.4),
                new PathPoint(6.40, 7.30, PRELOAD_START_DEG, 2.2),
                new PathPoint(6.15, PRELOAD_LANE_Y, PRELOAD_START_DEG, 2.2),
                // Square, on the lane and tucked before the trench's field-side end (x 5.22).
                new PathPoint(TRENCH_EXIT_X, PRELOAD_LANE_Y, PRELOAD_START_DEG, TRENCH_SPEED).gated(TRENCH_GATE_M),
                new PathPoint(3.75, PRELOAD_LANE_Y, PRELOAD_START_DEG, 3.0),
                new PathPoint(WIDE_DASH_SHOT_X, WIDE_DASH_SHOT_Y, shot, 2.0));
    }

    static List<List<PathPoint>> wideDashPaths(boolean right) {
        List<List<PathPoint>> left = List.of(wideDashLeftOut(), wideDashLeftReturn());
        return right ? left.stream().map(AutoRoutines::mirrored).toList() : left;
    }

    /**
     * The volley: at least this, then until the hopper is clear, at most what is left of auto.
     */
    static final double WIDE_DASH_SHOT_MIN_S = 1.0;
    static final double WIDE_DASH_SHOT_MAX_S = 6.0;

    /**
     * Wait at the trench preload's start, one short dip into the Fuel, back through the same
     * trench and a preset volley by the guardrail. The preset aims on a hub tag when the shooter's camera
     * sees one and otherwise on the pose the path arrived at, with the shot table's setting for that
     * distance: it never waits for a camera-qualified pose.
     */
    static List<RoutineStep> wideDashSteps(boolean right) {
        var p = wideDashPaths(right);
        return List.of(
                new RoutineStep.Request(RobotRequest.HOME_DEPLOY),
                new RoutineStep.Request(RobotRequest.HOME_HOOD),
                new RoutineStep.Request(RobotRequest.STOW_INTAKE),
                new RoutineStep.WaitUntil(WIDE_DASH_LEAVE_AT_S),
                new RoutineStep.Power(PowerState.AUTO_FIRST_SEGMENT),
                new RoutineStep.DrivePath("Trench dip out", p.get(0), PATH_TIMEOUT_S,
                        WIDE_DASH_INTAKE_OUT_AT, RobotRequest.START_INTAKE),
                // The trench gate on the way back waits for a confirmed tuck: 2 m from the arm's top.
                // The rollers stop first: an intake still asked to run is not pulled in.
                new RoutineStep.Request(RobotRequest.STOP_INTAKE),
                new RoutineStep.Request(RobotRequest.STOW_INTAKE),
                new RoutineStep.Request(RobotRequest.WARMUP_SCORE),
                new RoutineStep.Power(PowerState.AUTO_FIRST_SEGMENT),
                new RoutineStep.DrivePath("Trench dip back through trench", p.get(1), PATH_TIMEOUT_S),
                new RoutineStep.PresetShot(WIDE_DASH_SHOT_MIN_S, WIDE_DASH_SHOT_MAX_S),
                new RoutineStep.Request(RobotRequest.IDLE),
                new RoutineStep.Request(RobotRequest.STOW_INTAKE));
    }

    public static CatalystCommand wideDash(AutoContext ctx, boolean right, String label) {
        configureField();
        return toCommand(wideDashSteps(right), ctx).withName(label);
    }

    /** Bumper-only arc from the same placed trench start as the sweep; intake remains tucked. */
    static List<PathPoint> disruptorPath() {
        return List.of(
                new PathPoint(START_X, TRENCH_Y, -90, TRENCH_SPEED),
                new PathPoint(TRENCH_EXIT_X, TRENCH_Y, -90, TRENCH_SPEED),
                // Curve only after the whole tucked bumper is past the trench/barrier.
                new PathPoint(6.50, 7.05, -90, SHALLOW_ENTRY_SPEED),
                new PathPoint(7.00, 6.35, -90, 2.2).gated(BUMP_GATE_M),
                // At this fixed heading the tucked half-width is .451 m: x7.60 leaves
                // .1695 m inside the existing centre-line exclusion before tracking error.
                new PathPoint(7.60, 5.85, -90, SHALLOW_ENTRY_SPEED),
                new PathPoint(7.60, 5.35, -90, SHALLOW_ENTRY_SPEED),
                // Straight finish avoids a projected-end stop with residual lateral error.
                new PathPoint(7.60, 3.00, -90, SWEEP_SPEED));
    }

    static List<PathPoint> disruptorPath(boolean right) {
        return right ? mirrored(disruptorPath()) : disruptorPath();
    }

    private static void retainDisruptorStow(RobotManager manager) {
        manager.stopIntake();
        manager.stopEject();
        manager.idleRequest();
        manager.stowDeployRequest();
    }

    /** Tuck before departure, retain that request throughout, and finish with neutral drivetrain. */
    public static CatalystCommand disruptor(AutoContext ctx) {
        return disruptor(ctx, false);
    }

    public static CatalystCommand disruptor(AutoContext ctx, boolean right) {
        configureField();
        BooleanSupplier tucked = () -> ctx.intakeStowed() != null && ctx.intakeStowed().getAsBoolean();
        CatalystCommand waitForTuck = ctx.drive().run(() -> {
            retainDisruptorStow(ctx.robotManager());
            ctx.drive().driveFieldAbsolute(0, 0, 0);
        }).untilTrue(tucked).withTimeout(CENTER_STOW_TIMEOUT_S);
        CatalystCommand curve = pathCommand(new RoutineStep.DrivePath("Disruptor bumper curve",
                disruptorPath(right), 12.0), ctx, new boolean[] {false}, true);
        return Commands.sequence(waitForTuck, Commands.either(curve, Commands.none(), tucked))
                .beforeStarting(() -> {
                    retainDisruptorStow(ctx.robotManager());
                    ctx.drive().driveFieldAbsolute(0, 0, 0);
                    if (ctx.power() != null) ctx.power().request(PowerState.AUTO_FIRST_SEGMENT);
                })
                .withTimeout(AUTO_DEADLINE_S)
                .finallyDo(() -> {
                    if (ctx.movingAim() != null) ctx.movingAim().end();
                    retainDisruptorStow(ctx.robotManager());
                    if (ctx.power() != null) ctx.power().request(PowerState.IDLE);
                    ctx.drive().driveFieldAbsolute(0, 0, 0);
                }).withName(right ? "Right trench disruptor" : "Left trench disruptor");
    }

    private static List<RoutineStep> sweepCycle(
            String label, RoutineStep out, List<PathPoint> back, List<PathPoint> shooting, PowerState intakePower,
            double volleyMaxSeconds, boolean finalVolley) {
        // The actual return drives its last fully clear 1.25 metres under SOTF. Keep the authored
        // travel caps: a low waypoint cap before clearance would plan braking on the ramp.
        List<PathPoint> backAndShooting = back;
        return List.of(
                new RoutineStep.Power(intakePower),
                out,
                // Release held collection intent without retracting the deployed carriage.
                new RoutineStep.Request(RobotRequest.STOP_INTAKE),
                // The shooter spins up on the way back; in auto RobotManager keeps a warm-up it was
                // asked for.
                new RoutineStep.Request(RobotRequest.WARMUP_SCORE),
                // Warm-up changes power to SCORING on entry. Restore travel torque for the bump;
                // PREPARE_SCORE at the clear shooting point restores the scoring limits.
                new RoutineStep.Power(intakePower),
                // Cross with travel power, then score while moving only after full-body clearance.
                (finalVolley
                        ? new RoutineStep.DrivePath(label + " return to stationary shot", backAndShooting, PATH_TIMEOUT_S)
                        : new RoutineStep.DrivePath(label + " return to shot", backAndShooting, PATH_TIMEOUT_S,
                                back.size() - 2, RobotRequest.PREPARE_SCORE, back.size() - 2)).withDeployedBump(),
                // Keep the normal request through a short finish after the real moving volley.
                // Both moving and stopped phases preserve every normal readiness gate.
                new RoutineStep.Request(RobotRequest.PREPARE_SCORE),
                new RoutineStep.AimedShotEither(
                        new RoutineStep.AimedShot(Math.min(finalVolley ? BLIND_SHOT_SHORTEST_S : FIRST_VOLLEY_MIN_S, volleyMaxSeconds), volleyMaxSeconds, finalVolley),
                        // No camera: nothing was shot on the way here (the fallback shot is made
                        // standing still), so this is all of it - the hood has to come up first.
                        new RoutineStep.AimedShot(Math.min(finalVolley ? BLIND_SHOT_SHORTEST_S : FIRST_VOLLEY_MIN_S, volleyMaxSeconds), volleyMaxSeconds, finalVolley)),
                new RoutineStep.Request(RobotRequest.IDLE));
    }

    /** DoNothingAuto's own starting point is already blue in 581's source: {@code Point.ofBlue(kZero)}. */
    private static final Pose2d DO_NOTHING_START = Pose2d.ZERO;

    /**
     * 581's literal is red; store it as blue by pathflipping by hand ({@code FIELD_LENGTH_M - x},
     * {@code FIELD_WIDTH_M - y}, {@code deg + 180}) so {@link AllianceFlipUtil#flip(Pose2d)} - the
     * inverse of the same transform - reconstructs 581's exact number when this routine runs on Red.
     */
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
                new RoutineStep.Power(PowerState.AUTO_FIRST_SEGMENT),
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
     * 581 *SpecialAuto: home, then {@code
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
                new RoutineStep.Power(PowerState.AUTO_FIRST_SEGMENT),
                new RoutineStep.Request(RobotRequest.START_INTAKE),
                new RoutineStep.DriveTo("Cross midline", farBlue, CROSS_MIDLINE_TIMEOUT_S),
                new RoutineStep.DriveTo("Back toward hub", cancelIntakeBlue, CROSS_MIDLINE_TIMEOUT_S),
                new RoutineStep.Request(RobotRequest.STOP_INTAKE),
                new RoutineStep.Request(RobotRequest.WARMUP_SCORE),
                new RoutineStep.Power(PowerState.AUTO_FIRST_SEGMENT),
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

    static CatalystCommand toCommand(List<RoutineStep> steps, AutoContext ctx) {
        double[] startedAt = {Double.NaN};
        boolean[] lost = {false};
        int startupCount = 0;
        while (startupCount < steps.size() && isStartupAction(steps.get(startupCount))) {
            startupCount++;
        }
        List<RoutineStep> startup = steps.subList(0, startupCount);
        List<Command> commands = toCommands(steps.subList(startupCount, steps.size()), ctx, startedAt, lost);
        return Commands.sequence(commands.toArray(Command[]::new))
                .beforeStarting(() -> {
                    startedAt[0] = org.wpilib.system.Timer.getTimestamp();
                    routineStartedAt = startedAt[0];
                    GLIDE.set(false);
                    lost[0] = false;
                    // Clear held driver intent before authored requests reissue collection/stow.
                    ctx.robotManager().stopIntake();
                    ctx.robotManager().stopEject();
                    // Each runOnce in a sequence costs a scheduler transition. These initial
                    // requests do not wait for motion: issue them in order before the first leg.
                    // The exact bump-return preparation is batched separately at that leg's start;
                    // synchronous warm-up afterTransition must precede restoring travel power.
                    for (RoutineStep step : startup) {
                        if (step instanceof RoutineStep.Request r) {
                            requestAction(r.request(), ctx.robotManager()).run();
                        } else if (step instanceof RoutineStep.Power p && ctx.power() != null) {
                            ctx.power().request(p.state());
                        }
                    }
                })
                .withTimeout(AUTO_DEADLINE_S)
                .finallyDo(interrupted -> {
                    if (ctx.movingAim() != null) {
                        ctx.movingAim().end();
                    }
                    // A gliding routine cut off by the deadline lets the wheels coast on.
                    if (GLIDE.get() && interrupted) release(ctx.drive());
                    else ctx.drive().driveFieldAbsolute(0, 0, 0);
                    ctx.robotManager().stopIntake();
                    ctx.robotManager().stopEject();
                    ctx.robotManager().idleRequest();
                });
    }

    private static boolean isStartupAction(RoutineStep step) {
        return step instanceof RoutineStep.Power || step instanceof RoutineStep.Request r
                && (r.request() == RobotRequest.HOME_DEPLOY || r.request() == RobotRequest.HOME_HOOD
                    || r.request() == RobotRequest.STOW_INTAKE || r.request() == RobotRequest.START_INTAKE
                    || r.request() == RobotRequest.WARMUP_SCORE);
    }

    /**
     * A path that ran out of time without arriving has left the robot somewhere the rest of the routine
     * was not written for - held in a trench by another robot, say, where the next path would turn it
     * round. From then on every step is skipped: the intake and the shooter are stopped once, and the
     * robot stays where it is until teleop.
     */
    private static Command unlessLost(Command step, boolean[] lost) {
        return Commands.either(step, Commands.runOnce(() -> { }).withName("Skipped: the routine lost its way"),
                () -> !lost[0]).withName(step.name());
    }

    private static List<Command> toCommands(
            List<RoutineStep> steps, AutoContext ctx, double[] startedAt, boolean[] lost) {
        List<Command> commands = new ArrayList<>();
        int adaptiveFirst = adaptiveFirstVolleyIndex(steps);
        for (int index = 0; index < steps.size(); index++) {
            RoutineStep.DrivePath collection = null;
            if (steps.get(index) instanceof RoutineStep.DrivePath plain) {
                collection = plain;
            } else if (steps.get(index) instanceof RoutineStep.DrivePathEither either
                    && either.whenPoseIsFresh().equals(either.otherwise())) {
                // Both camera cases must be exactly the same request/path. Differing fallback
                // routes retain their original runtime choice and independent commands.
                collection = either.whenPoseIsFresh();
            }
            if (collection != null && collection.request() == RobotRequest.START_INTAKE
                    && hasReturnPreparationAt(steps, index + 1)) {
                RoutineStep.DrivePath back = (RoutineStep.DrivePath) steps.get(index + 4);
                PathPoint end = collection.bluePoints().get(collection.bluePoints().size() - 1);
                PathPoint start = back.bluePoints().get(0);
                if (Math.hypot(end.x() - start.x(), end.y() - start.y()) < 1e-6
                        && Math.abs(Math.IEEEremainder(end.headingDeg() - start.headingDeg(), 360)) < 1e-6) {
                    // One follower plans bounded corner braking, without imposing zero speed
                    // at the collection endpoint or restarting its acceleration for the return.
                    List<PathPoint> joinedPoints = new ArrayList<>(collection.bluePoints());
                    joinedPoints.addAll(back.bluePoints().subList(1, back.bluePoints().size()));
                    int offset = collection.bluePoints().size() - 1;
                    var continuous = new RoutineStep.DrivePath(back.label(), List.copyOf(joinedPoints),
                            Math.min(AUTO_DEADLINE_S, collection.timeoutSeconds() + back.timeoutSeconds()),
                            back.requestAtPoint() < 0 ? -1 : offset + back.requestAtPoint(), back.request(),
                            back.shootFromPoint() < 0 ? -1 : offset + back.shootFromPoint(),
                            back.bumpMode());
                    var handoff = new CollectionReturnHandoff(collection, offset,
                            List.copyOf(steps.subList(index + 1, index + 4)));
                    commands.add(unlessLost(pathCommand(continuous, ctx, lost, false, handoff), lost));
                    index += 4;
                    continue;
                }
            }
            if (hasReturnPreparationAt(steps, index)) {
                int preparationAt = index;
                RoutineStep.DrivePath back = (RoutineStep.DrivePath) steps.get(index + 3);
                commands.add(unlessLost(pathCommand(back, ctx, lost).beforeStarting(() -> {
                    // Preserve the authored order without three runOnce scheduler handovers.
                    // warmupScoreRequest transitions and requests its power synchronously;
                    // restoring AUTO here therefore leaves travel torque in place from frame one.
                    for (int j = 0; j < 3; j++) {
                        RoutineStep preparation = steps.get(preparationAt + j);
                        if (preparation instanceof RoutineStep.Request r) {
                            requestAction(r.request(), ctx.robotManager()).run();
                        } else if (preparation instanceof RoutineStep.Power p && ctx.power() != null) {
                            ctx.power().request(p.state());
                        }
                    }
                }), lost));
                index += 3;
                continue;
            }
            RoutineStep step = steps.get(index);
            boolean adaptFirst = index == adaptiveFirst;
            commands.add(unlessLost(
                    switch (step) {
                        case RoutineStep.DriveTo d -> driveCommand(d, ctx.drive(), ctx.red());
                        case RoutineStep.DrivePath p -> pathCommand(p, ctx, lost);
                        case RoutineStep.DrivePathEither e -> Commands.either(
                                        pathCommand(e.whenPoseIsFresh(), ctx, lost),
                                        pathCommand(e.otherwise(), ctx, lost),
                                        () -> {
                                            boolean fresh = ctx.poseIsFresh() == null || ctx.poseIsFresh().getAsBoolean();
                                            CatalystLog.log("Numbers/Auto/Chose",
                                                    (fresh ? e.whenPoseIsFresh() : e.otherwise()).label());
                                            return fresh;
                                        })
                                .withName(e.whenPoseIsFresh().label() + " or " + e.otherwise().label());
                        case RoutineStep.OnlyIfBefore o -> Commands.either(
                                        Commands.sequence(toCommands(o.steps(), ctx, startedAt, lost).toArray(Command[]::new)),
                                        Commands.runOnce(() -> CatalystLog.log("Numbers/Auto/Skipped",
                                                "no time left for the rest: " + String.format("%.1f",
                                                        org.wpilib.system.Timer.getTimestamp() - startedAt[0]) + " s gone")),
                                        () -> org.wpilib.system.Timer.getTimestamp() - startedAt[0] < o.beforeSeconds())
                                .withName("Only before " + o.beforeSeconds() + " s");
                        case RoutineStep.Request r -> Commands.runOnce(requestAction(r.request(), ctx.robotManager()))
                                .withName(r.request().name());
                        case RoutineStep.WaitSeconds w -> Commands.waitSeconds(w.seconds());
                        case RoutineStep.PresetShot s -> ctx.aimedShot() != null
                                ? ctx.aimedShot().presetShot(s.minSeconds(), s.maxSeconds())
                                : Commands.waitSeconds(s.maxSeconds());
                        case RoutineStep.Glide g -> Commands.runOnce(() -> GLIDE.set(true)).withName("Glide");
                        case RoutineStep.WaitUntil w -> Commands.waitUntil(
                                        () -> org.wpilib.system.Timer.getTimestamp() - startedAt[0] >= w.routineSeconds())
                                .withName("Wait until " + w.routineSeconds() + " s");
                        case RoutineStep.ShotBy s -> Commands.defer(() -> {
                            double left = s.finishBySeconds() - (org.wpilib.system.Timer.getTimestamp() - startedAt[0]);
                            CatalystLog.log("Numbers/Auto/ShotBySeconds", left);
                            if (left <= 0) return Commands.none();
                            return aimedShotCommand(new RoutineStep.AimedShot(Math.min(s.minSeconds(), left), left),
                                    ctx, startedAt);
                        }, ctx.drive()).withName("Aimed shot, over by " + s.finishBySeconds() + " s");
                        case RoutineStep.AimedShot a -> aimedShotCommand(a, ctx, startedAt);
                        case RoutineStep.AimedShotEither e -> Commands.either(
                                        adaptFirst ? firstVolleyCommand(e.whenPoseIsFresh(), ctx, startedAt)
                                                : aimedShotCommand(e.whenPoseIsFresh(), ctx, startedAt),
                                        adaptFirst ? firstVolleyCommand(e.otherwise(), ctx, startedAt)
                                                : aimedShotCommand(e.otherwise(), ctx, startedAt),
                                        () -> ctx.poseIsFresh() == null || ctx.poseIsFresh().getAsBoolean())
                                .withName("Aimed shot, by the pose");
                        case RoutineStep.Power p -> Commands.runOnce(() -> {
                                    if (ctx.power() != null) {
                                        ctx.power().request(p.state());
                                    }
                                })
                                .withName("Power " + p.state().name());
                    }, lost));
        }
        return commands;
    }

    /** Only a real moving-shot bump return has this nonblocking, ordered preparation group. */
    static boolean hasReturnPreparationAt(List<RoutineStep> steps, int index) {
        if (index < 0 || index + 3 >= steps.size()) return false;
        return steps.get(index).equals(new RoutineStep.Request(RobotRequest.STOP_INTAKE))
                && steps.get(index + 1).equals(new RoutineStep.Request(RobotRequest.WARMUP_SCORE))
                && steps.get(index + 2).equals(new RoutineStep.Power(PowerState.AUTO_FIRST_SEGMENT))
                && steps.get(index + 3) instanceof RoutineStep.DrivePath back
                && (((back.request() == RobotRequest.PREPARE_SCORE || back.request() == RobotRequest.WARMUP_SCORE)
                            && back.shootFromPoint() >= 0)
                        || (back.request() == null && back.shootFromPoint() == -1))
                && containsBumpCrossing(back.bluePoints());
    }

    /** Collection prespin belongs only to the registered deep outward legs and their safe markers. */
    static boolean startsDeepCollectionWarmup(RoutineStep.DrivePath step) {
        if (step.request() != RobotRequest.START_INTAKE) return false;
        for (boolean right : new boolean[] {false, true}) {
            var paths = trenchBumpPaths(right, true);
            // First-pass prespin starts at the collection-to-return handoff, before the bump.
            if (step.requestAtPoint() == INTAKE_OUT_AT_SWEEP_2
                    && step.bluePoints().equals(paths.get(3))) return true;
        }
        return false;
    }

    static int adaptiveFirstVolleyIndex(List<RoutineStep> steps) {
        // Explicit sweep metadata plus its immediate follow-up admission excludes one-pass,
        // legacy volleys and the nested second cycle from this first-volley policy.
        for (int i = 0; i < steps.size(); i++) {
            if (!(steps.get(i) instanceof RoutineStep.AimedShotEither shot)) continue;
            if (!isFirstVolley(shot.whenPoseIsFresh()) || !isFirstVolley(shot.otherwise())) continue;
            for (int j = i + 1; j < steps.size(); j++) {
                if (steps.get(j) instanceof RoutineStep.Request r && r.request() == RobotRequest.IDLE) continue;
                if (steps.get(j) instanceof RoutineStep.OnlyIfBefore admission
                        && Math.abs(admission.beforeSeconds() - SWEEP_2_LATEST_START_S) < 1e-9) return i;
                break;
            }
        }
        return -1;
    }

    private static Command firstVolleyCommand(RoutineStep.AimedShot shot, AutoContext ctx, double[] startedAt) {
        return Commands.defer(() -> {
            double elapsed = org.wpilib.system.Timer.getTimestamp() - startedAt[0];
            // A Dolphin first volley carries a shorter maximum: it leaves that much sooner.
            double early = Math.max(0, FIRST_VOLLEY_MAX_S - shot.maxSeconds());
            double maximum = firstVolleyFinishSeconds(elapsed) - early;
            CatalystLog.log("Numbers/Auto/FirstVolleyMaxSeconds", maximum);
            if (maximum <= 0) return Commands.none();
            return aimedShotCommand(new RoutineStep.AimedShot(Math.min(shot.minSeconds(), maximum), maximum), ctx, startedAt);
        }, ctx.drive()).withName("First volley with second-pass reserve");
    }

    private static Command aimedShotCommand(RoutineStep.AimedShot a, AutoContext ctx, double[] startedAt) {
        if (a.useRemainingAutoTime()) {
            // Evaluate at the final volley's actual start, after both paths. No later collection
            // remains: keep feeding until clear, leaving scheduler cleanup headroom before the
            // independent absolute timeout. Nested deferred/race completion needs several ticks.
            return Commands.defer(() -> {
                double remaining = remainingAutoSeconds(startedAt[0], org.wpilib.system.Timer.getTimestamp());
                if (remaining <= 0) return Commands.none();
                return aimedShotCommand(new RoutineStep.AimedShot(Math.min(a.minSeconds(), remaining), remaining),
                        ctx, startedAt);
            }, ctx.drive()).withName("Final volley until clear or auto deadline");
        }
        return ctx.aimedShot() != null
                ? ctx.aimedShot().shoot(a.minSeconds(), a.maxSeconds(), VOLLEY_TARGET::get)
                : Commands.waitSeconds(a.maxSeconds());
    }

    static double remainingAutoSeconds(double startedAt, double now) {
        return Double.isFinite(startedAt) && Double.isFinite(now) && now >= startedAt
                ? Math.max(0, AUTO_DEADLINE_S - FINAL_VOLLEY_CLEANUP_S - (now - startedAt)) : 0;
    }

    private static CatalystCommand driveCommand(RoutineStep.DriveTo step, SwerveSubsystem drive, BooleanSupplier red) {
        return drive.driveToPose(() -> mirrored(step.blueTarget(), red), TRANSLATION_KP, POSE_TOLERANCE_M)
                .withTimeout(step.timeoutSeconds())
                .withName(step.label());
    }

    /** How hard the heading is pulled to the path's, and the most it may turn, while a path is followed. */
    private static final double PATH_HEADING_KP = 5.0;
    private static final double PATH_MAX_TURN_RADPS = 4.5;
    private static final double BUMP_MAX_TURN_RADPS = 1.5;
    private static final double BUMP_TURN_INCLINATION_DEG = 3.0;
    private static final double BUMP_TRANSLATING_MPS = .8;

    /** Identify an authored straight bump crossing, including sideways travel, without using labels. */
    static boolean containsBumpCrossing(List<PathPoint> points) {
        double centerX = RebuiltField.BLUE_HUB_CENTER.getX();
        double halfRampX = 44.4 * .0254 / 2.0;
        for (int i = 1; i < points.size(); i++) {
            PathPoint a = points.get(i - 1);
            PathPoint b = points.get(i);
            boolean spansRamp = Math.min(a.x(), b.x()) < centerX - halfRampX
                    && Math.max(a.x(), b.x()) > centerX + halfRampX;
            boolean inLane = Math.abs(a.y() - b.y()) < 1e-6
                    && (Math.abs(a.y() - BUMP_Y) < 1e-6
                        || Math.abs(a.y() - (RebuiltField.FIELD_WIDTH_Y - BUMP_Y)) < 1e-6);
            boolean constantHeading = Double.isFinite(a.headingDeg())
                    && Math.abs(Math.IEEEremainder(b.headingDeg() - a.headingDeg(), 360.0)) < 1e-6;
            if (spansRamp && inLane && constantHeading) return true;
        }
        return false;
    }

    /** Only the nearest entry gate of the physical crossing receives its explicit bump policy. */
    static int bumpEntryGate(List<PathPoint> points) {
        var crossing = BumpTraversal.find(points);
        if (crossing == null) return -1;
        for (int i = 1; i < points.size(); i++) {
            PathPoint a = points.get(i - 1), b = points.get(i);
            if (Math.abs(a.y() - crossing.laneY()) > 1e-6
                    || Math.abs(b.y() - crossing.laneY()) > 1e-6
                    || (a.x() - crossing.centerX()) * (b.x() - crossing.centerX()) >= 0) continue;
            for (int j = i - 1; j >= 0; j--) {
                PathPoint p = points.get(j);
                if (Math.abs(p.y() - crossing.laneY()) > 1e-6
                        || Math.abs(Math.IEEEremainder(p.headingDeg() - crossing.headingDeg(), 360)) > 1e-6)
                    return -1;
                if (p.gateM() > 0) return p.gateM() <= .15 ? j : -1;
            }
            return -1;
        }
        return -1;
    }

    /** Keep wheel-speed headroom for translation while a fresh IMU says the bump is loaded. */
    static double pathTurnRate(double requestedRadps, boolean bumpPath, boolean holdingAtGate,
            double vxMps, double vyMps, double freshInclinationDeg) {
        boolean loadedTransit = bumpPath && !holdingAtGate
                && Math.hypot(vxMps, vyMps) >= BUMP_TRANSLATING_MPS
                && Double.isFinite(freshInclinationDeg)
                && freshInclinationDeg >= BUMP_TURN_INCLINATION_DEG;
        double radius = Math.hypot(Constants.Chassis.MODULE_X_IN, Constants.Chassis.MODULE_Y_IN) * .0254;
        double nativeSpeed = TunerConstants.kSpeedAt12Volts.in(org.wpilib.units.Units.MetersPerSecond);
        double headroom = Math.max(0, (nativeSpeed - Math.hypot(vxMps, vyMps)) / radius);
        double cap = loadedTransit ? Math.min(BUMP_MAX_TURN_RADPS, headroom) : PATH_MAX_TURN_RADPS;
        return Math.clamp(requestedRadps, -cap, cap);
    }

    static boolean crossingRequestAllowed(RobotRequest request, BumpTraversal.Result crossing,
            boolean levelForShot) {
        if (request == RobotRequest.START_INTAKE) return crossing.completionAllowed();
        return request != RobotRequest.PREPARE_SCORE || levelForShot;
    }

    /** Post-clearance scoring speed is physical even when pose/readiness keeps the aim inactive. */
    static double[] scoringTranslation(double vx, double vy) {
        double speed = Math.hypot(vx, vy);
        double scale = speed > SHOOTING_SPEED ? SHOOTING_SPEED / speed : 1;
        return new double[] {vx * scale, vy * scale};
    }

    /**
     * Follow a path with {@link PathFollower}. The points are mirrored for Red as the leg starts, so one
     * built before the alliance was known still drives the right way.
     */
    private static CatalystCommand pathCommand(RoutineStep.DrivePath step, AutoContext ctx, boolean[] lost) {
        return pathCommand(step, ctx, lost, false);
    }

    private record CollectionReturnHandoff(RoutineStep.DrivePath collection,
            int preparationPoint, List<RoutineStep> preparation) {}

    private static CatalystCommand pathCommand(RoutineStep.DrivePath step, AutoContext ctx,
            boolean[] lost, boolean retainTuck) {
        return pathCommand(step, ctx, lost, retainTuck, null);
    }

    private static CatalystCommand pathCommand(RoutineStep.DrivePath step, AutoContext ctx,
            boolean[] lost, boolean retainTuck, CollectionReturnHandoff handoff) {
        SwerveSubsystem drive = ctx.drive();
        BooleanSupplier red = ctx.red();
        PathFollower[] follower = new PathFollower[1];
        BumpTraversal[] traversal = new BumpTraversal[1];
        BumpWatchdog[] watchdog = new BumpWatchdog[1];
        PathMotionGuard[] motionGuard = new PathMotionGuard[1];
        boolean navigationGuarded = ctx.navigationPose() != null || ctx.navigationUsable() != null;
        boolean[] navigationHeld = {false};
        double[] last = new double[1];
        PathArrival arrival = new PathArrival();
        boolean[] asked = new boolean[1];
        boolean[] collectionStarted = {false};
        boolean[] returnPrepared = {false};
        boolean secondTrenchCollection = handoff != null && startsDeepCollectionWarmup(handoff.collection());
        var activePoints = new java.util.concurrent.atomic.AtomicReference<List<PathPoint>>();
        boolean bumpPath = containsBumpCrossing(step.bluePoints());
        // The hood comes up at the first clear point after the ramp, ahead of any shooting stretch.
        int hoodPoint = step.shootFromPoint() > 0 ? step.shootFromPoint() - 1 : step.bluePoints().size() - 2;
        int bumpEntry = bumpEntryGate(step.bluePoints());
        boolean deployedBump = !retainTuck && step.bumpMode() == RoutineStep.BumpMode.DEPLOYED;
        boolean collectionPrespin = startsDeepCollectionWarmup(step);
        Unstick unstick = new Unstick();
        AutoShotYawHandoff yawHandoff = new AutoShotYawHandoff();
        frc.robot.drive.AutoTravelDrive travel = new frc.robot.drive.AutoTravelDrive();
        Runnable stop = () -> drive.driveFieldAbsolute(0, 0, 0);
        Runnable activeFrame = () -> {
                    double now = org.wpilib.system.Timer.getTimestamp();
                    Pose2d pose = ctx.navigationPose() == null ? drive.getPose() : ctx.navigationPose().get();
                    if (navigationGuarded) {
                        boolean usable = ctx.navigationUsable() == null || ctx.navigationUsable().getAsBoolean();
                        PathMotionGuard.Decision motion = motionGuard[0].update(now, pose, usable);
                        CatalystLog.log("Numbers/Auto/NavigationMotion", motion.name());
                        CatalystLog.log("Numbers/Auto/NavigationMotionWhy", motionGuard[0].reason());
                        if (motion != PathMotionGuard.Decision.TRACK) {
                            if (motion != PathMotionGuard.Decision.RESUME) {
                                // Preserve cleared gates and the bump's original timeout, but never
                                // carry old speed or a partially confirmed level interval through a fault.
                                follower[0].pauseMotion();
                                traversal[0].pauseMotion(now);
                                if (!navigationHeld[0]) {
                                    asked[0] = false;
                                    // idleRequest clears autonomous collection intent. On a
                                    // validated resume, repeat its original safe marker request.
                                    if (handoff != null && !returnPrepared[0]) collectionStarted[0] = false;
                                    unstick.reset();
                                }
                                navigationHeld[0] = true;
                                last[0] = now;
                                if (ctx.movingAim() != null) ctx.movingAim().end();
                                ctx.robotManager().idleRequest();
                                if (step.shootFromPoint() >= 0) {
                                    ctx.robotManager().warmupScoreRequest();
                                    if (ctx.power() != null) ctx.power().request(PowerState.AUTO_FIRST_SEGMENT);
                                }
                                drive.driveFieldAbsolute(0, 0, 0);
                                return;
                            }
                            navigationHeld[0] = false;
                        }
                    }
                    if (retainTuck) {
                        retainDisruptorStow(ctx.robotManager());
                        // IDLE can overwrite startup travel power on its first transition.
                        // This routine keeps its existing travel allowance until cleanup.
                        if (ctx.power() != null) ctx.power().request(PowerState.AUTO_FIRST_SEGMENT);
                        if (ctx.intakeStowed() == null || !ctx.intakeStowed().getAsBoolean()) {
                            drive.driveFieldAbsolute(0, 0, 0);
                            return;
                        }
                    }
                    double dt = Math.clamp(now - last[0], 0.0, 0.1);
                    last[0] = now;
                    // Into a trench only with the intake tucked in: out, it reaches past the bumper,
                    // and after a shot it is still on its way back.
                    boolean tucked = ctx.intakeStowed() == null || ctx.intakeStowed().getAsBoolean();
                    boolean bumpReady = ctx.intakeBumpReady() == null ? tucked
                            : ctx.intakeBumpReady().getAsBoolean();
                    PathFollower.Output out = follower[0].update(
                            pose.getX(), pose.getY(), pose.getRotation().getDegrees(), dt,
                            gate -> gate == bumpEntry && !retainTuck ? deployedBump || bumpReady : tucked,
                            gate -> !(deployedBump && gate == bumpEntry));
                    if (navigationGuarded) motionGuard[0].projected(pose, out.progressM());
                    // Spin only the rollers during the already tucked second trench transit.
                    // Carriage deployment still waits for its original full-clear marker.
                    if (secondTrenchCollection) {
                        ctx.robotManager().setAutoIntakeRollerPrespin(!collectionStarted[0] && !returnPrepared[0]
                                && out.progressM() >= follower[0].distanceAt(INTAKE_OUT_AT_SWEEP_2 - 1));
                    }
                    if (handoff != null && !returnPrepared[0]
                            && out.progressM() >= follower[0].distanceAt(handoff.preparationPoint())) {
                        // Transition mechanism intent once, in this same drive frame. The
                        // intake remains deployed; WARMUP keeps the hood down across the bump.
                        returnPrepared[0] = true;
                        for (RoutineStep preparation : handoff.preparation()) {
                            if (preparation instanceof RoutineStep.Request r) {
                                requestAction(r.request(), ctx.robotManager()).run();
                            } else if (preparation instanceof RoutineStep.Power p && ctx.power() != null) {
                                ctx.power().request(p.state());
                            }
                        }
                        // The return's bump policy must not act on the initial trench crossing.
                        traversal[0] = new BumpTraversal(activePoints.get(), deployedBump
                                ? RoutineStep.BumpMode.DEPLOYED : RoutineStep.BumpMode.SQUARE_TUCKED);
                    }
                    CatalystLog.log("Numbers/Auto/IntakeTucked", tucked);
                    CatalystLog.log("Numbers/Auto/IntakeBumpReady", bumpReady);
                    double inclination = ctx.robotManager().chassisInclinationDeg();
                    BumpTraversal.Result crossing = traversal[0].update(out, pose.getX(), pose.getY(),
                            pose.getRotation().getDegrees(), inclination,
                            !retainTuck && bumpEntry >= 0 ? bumpReady : tucked, now);
                    // Deployed sweep returns only: a guard hold that outlasts the watchdog forfeits
                    // the rest of the leg to the authored path so the routine still crosses and shoots.
                    BUMP_ENGAGED.set(bumpPath && traversal[0].engaged(now));
                    if (deployedBump && bumpPath && watchdog[0] != null) {
                        crossing = watchdog[0].filter(crossing, out, now);
                        CatalystLog.log("Numbers/Auto/BumpForced", watchdog[0].forced());
                    }
                    // Never begin a crossing the deadline would cut short; once committed, finish it.
                    boolean holdForTime = bumpPath && !traversal[0].committed() && !crossing.physicalCrossing()
                            && !crossingFits(routineStartedAt, now);
                    CatalystLog.log("Numbers/Auto/BumpHeldForTime", holdForTime);
                    if (holdForTime) crossing = new BumpTraversal.Result(0, 0, out.headingDeg(), false, false, false);
                    if (handoff != null && !collectionStarted[0] && !returnPrepared[0]
                            && crossingRequestAllowed(RobotRequest.START_INTAKE, crossing, false)
                            && out.progressM() >= follower[0].distanceAt(handoff.collection().requestAtPoint())) {
                        collectionStarted[0] = true;
                        requestAction(RobotRequest.START_INTAKE, ctx.robotManager()).run();
                        if (startsDeepCollectionWarmup(handoff.collection())) {
                            ctx.robotManager().warmupScoreRequest();
                            if (ctx.power() != null) ctx.power().request(PowerState.AUTO_FIRST_SEGMENT);
                        }
                    }
                    double error = Math.toRadians(
                            Math.IEEEremainder(crossing.headingDeg() - pose.getRotation().getDegrees(), 360.0));
                    // Q24 showed saturated yaw correction while tilted, with near-total slip.
                    // The manager's cached angle is finite only with the existing fresh native IMU
                    // checks. Lower turn allocation preserves translation headroom, without
                    // consuming translation headroom. Open bump gates do not require stationary yaw alignment.
                    double turn = pathTurnRate(PATH_HEADING_KP * error, bumpPath, out.holdingAtGate(),
                            crossing.vx(), crossing.vy(), inclination);
                    if (crossing.completionAllowed()) arrival.observe(out);
                    // Wheel slip on a bump can advance XY odometry without clearing the incline.
                    // Keep travel power and path heading until the gyro also confirms a level chassis.
                    boolean levelForShot = crossing.shotAllowed() && ctx.robotManager().chassisLevelForShot();
                    // Prepare the hood during the clear return instead of paying its whole travel
                    // time after stopping. This warm-up flag cannot request conveyor feeding.
                    ctx.robotManager().setAutoWarmupClearForHood(bumpPath && levelForShot
                            && out.progressM() >= follower[0].distanceAt(hoodPoint));
                    boolean shooting = levelForShot && step.shootFromPoint() >= 0
                            && out.progressM() >= follower[0].distanceAt(step.shootFromPoint());
                    boolean preparing = levelForShot && step.requestAtPoint() >= 0
                            && out.progressM() >= follower[0].distanceAt(step.requestAtPoint());
                    if (asked[0] && step.shootFromPoint() >= 0 && !preparing) {
                        // Displacement or inclination took us back onto the crossing. Stop feeding
                        // now; ask again only in the clear shooting region with a level chassis.
                        asked[0] = false;
                        ctx.robotManager().idleRequest();
                        ctx.robotManager().warmupScoreRequest();
                        if (ctx.power() != null) {
                            ctx.power().request(PowerState.AUTO_FIRST_SEGMENT);
                        }
                    }
                    if (!asked[0] && step.request() != null
                            && crossingRequestAllowed(step.request(), crossing, levelForShot)
                            && out.progressM() >= follower[0].distanceAt(step.requestAtPoint())) {
                        asked[0] = true;
                        requestAction(step.request(), ctx.robotManager()).run();
                        if (collectionPrespin) {
                            // START first latches collection; WARMUP's resolved hopper idle keeps
                            // that intent and the hood down. Restore the unchanged travel allowance
                            // after its synchronous state power write, with no feed request or wait.
                            ctx.robotManager().warmupScoreRequest();
                            if (ctx.power() != null) ctx.power().request(PowerState.AUTO_FIRST_SEGMENT);
                        }
                    }
                    // A bump approach must not invoke the generic timed reverse. Follow the
                    // authored lane directly; collision rejoin and the path timeout still apply.
                    double[] v = crossing.physicalCrossing() || traversal[0].controlsApproach()
                            ? new double[] {crossing.vx(), crossing.vy()}
                            : unstick.adjust(crossing.vx(), crossing.vy(), pose.getX(), pose.getY(), now,
                                out.holdingAtGate(), bumpPath && (handoff == null || returnPrepared[0])
                                        || follower[0].inGateCrossing(pose.getX(), pose.getY()));
                    if (shooting) v = scoringTranslation(v[0], v[1]);
                    if (shooting) {
                        // Acquire the hub immediately after physical clearance, instead of
                        // interpolating collection yaw all the way to the path endpoint.
                        // Qualified moving aim still owns yaw when available; this coarse
                        // wheel/gyro bearing cannot authorize feeding by itself.
                        double hubX = RebuiltField.BLUE_HUB_CENTER.getX();
                        double hubY = RebuiltField.BLUE_HUB_CENTER.getY();
                        if (red.getAsBoolean()) {
                            hubX = FIELD_LENGTH_M - hubX;
                            hubY = FIELD_WIDTH_M - hubY;
                        }
                        double rearHeading = Math.atan2(hubY - pose.getY(), hubX - pose.getX()) + Math.PI;
                        double acquisitionError = Math.IEEEremainder(
                                rearHeading - pose.getRotation().getRadians(), 2 * Math.PI);
                        turn = Math.clamp(PATH_HEADING_KP * acquisitionError,
                                -PATH_MAX_TURN_RADPS, PATH_MAX_TURN_RADPS);
                    }
                    // A shooting leg: the path says where to go and the aim turns the robot. If the aim
                    // is not up (RobotManager has not begun the shot, or will not) the path's own
                    // heading stands, which on these legs is the back roughly at the hub anyway.
                    boolean aimed = shooting && ctx.movingAim() != null && ctx.movingAim().drive(v[0], v[1]);
                    turn = yawHandoff.fallbackTurn(turn, shooting, aimed);
                    if (!shooting && ctx.movingAim() != null && step.shootFromPoint() >= 0) {
                        // Shoved back before the shooting part: the aim is not led by a velocity
                        // the robot no longer has.
                        ctx.movingAim().end();
                    }
                    CatalystLog.log("Numbers/Auto/ShootingOnTheMove", aimed);
                    CatalystLog.log("Numbers/Auto/Path", handoff != null && !returnPrepared[0]
                            ? handoff.collection().label() : step.label());
                    CatalystLog.log("Numbers/Auto/OffPathM", out.offPathM());
                    CatalystLog.log("Numbers/Auto/ProgressM", out.progressM());
                    CatalystLog.log("Numbers/Auto/PathHeadingDeg", crossing.headingDeg());
                    CatalystLog.log("Numbers/Auto/PhysicalBumpCrossing", crossing.physicalCrossing());
                    CatalystLog.log("Numbers/Auto/BumpStatus", traversal[0].status());
                    CatalystLog.log("Numbers/Auto/BumpRunUp", traversal[0].controlsApproach());
                    CatalystLog.log("Numbers/Auto/RequestedVxMps", v[0]);
                    CatalystLog.log("Numbers/Auto/RequestedVyMps", v[1]);
                    CatalystLog.log("Numbers/Auto/PathTurnRadps", turn);
                    CatalystLog.log("Numbers/Auto/Rejoining", out.rejoining());
                    CatalystLog.log("Numbers/Auto/HoldingAtGate", out.holdingAtGate());
                    CatalystLog.log("Numbers/Auto/BackingOff", unstick.backingOff());
                    CatalystLog.log("Numbers/Auto/TimesBlocked", (long) unstick.timesBlocked());
                    if (!aimed) {
                        if (shooting && ctx.movingAim() != null) {
                            v = ctx.movingAim().limitTranslation(v[0], v[1]);
                            // Qualified aim owns yaw after first acquisition. Before that,
                            // the authored hub-facing yaw helps acquire a real camera pose.
                            // Feeding guards stay closed; translation retains its shot cap.
                        }
                        if (shooting) drive.driveFieldAbsolute(v[0], v[1], turn);
                        else travel.apply(drive.getDrivetrain(), v[0], v[1], turn);
                    }
                };
        return drive.run(() -> arrival.runFrame(activeFrame, stop))
                .beforeStarting(() -> {
                    boolean flip = red.getAsBoolean();
                    List<PathPoint> points = step.bluePoints().stream()
                            .map(p -> flip ? flipped(p) : p)
                            .toList();
                    activePoints.set(points);
                    VOLLEY_TARGET.set(bumpPath && step.bluePoints().getLast().x() < RebuiltField.BLUE_HUB_CENTER.getX()
                            ? new org.wpilib.math.geometry.Translation2d(points.getLast().x(), points.getLast().y()) : null);
                    follower[0] = new PathFollower(points, PathFollower.Limits.DEFAULT);
                    watchdog[0] = new BumpWatchdog();
                    if (bumpPath) {
                        PathPoint shot = step.bluePoints().get(step.bluePoints().size() - 1);
                        ctx.robotManager().setAutoWarmupDistanceMeters(Math.hypot(
                                RebuiltField.BLUE_HUB_CENTER.getX() - shot.x(),
                                RebuiltField.BLUE_HUB_CENTER.getY() - shot.y()));
                    } else {
                        ctx.robotManager().setAutoWarmupDistanceMeters(Double.NaN);
                    }
                    traversal[0] = handoff == null
                            ? new BumpTraversal(points, deployedBump
                                    ? RoutineStep.BumpMode.DEPLOYED : RoutineStep.BumpMode.SQUARE_TUCKED)
                            : new BumpTraversal(handoff.collection().bluePoints().stream()
                                    .map(p -> flip ? flipped(p) : p).toList());
                    motionGuard[0] = new PathMotionGuard(points);
                    navigationHeld[0] = false;
                    last[0] = org.wpilib.system.Timer.getTimestamp();
                    arrival.reset();
                    asked[0] = false;
                    collectionStarted[0] = false;
                    returnPrepared[0] = false;
                    unstick.reset();
                    yawHandoff.reset();
                })
                .untilTrue(arrival::reached)
                .finallyDo(interrupted -> {
                    BUMP_ENGAGED.set(false);
                    if (secondTrenchCollection) ctx.robotManager().setAutoIntakeRollerPrespin(false);
                    if (step.shootFromPoint() >= 0 && ctx.movingAim() != null) {
                        ctx.movingAim().end();
                    }
                    // Cut off short of the end while gliding: let the wheels coast on toward it.
                    if (GLIDE.get() && !arrival.reached()) release(drive);
                    else drive.driveFieldAbsolute(0, 0, 0);
                    if (!arrival.reached() && !lost[0]) {
                        // Out of time, or auto ended, short of the path's end.
                        lost[0] = true;
                        CatalystLog.log("Numbers/Auto/Lost", step.label());
                        ctx.robotManager().stopIntake();
                        ctx.robotManager().idleRequest();
                    }
                })
                .withTimeout(step.timeoutSeconds())
                .withName(step.label());
    }

    /** Completion belongs to the leg, rather than its last sample during race cancellation. */
    static final class PathArrival {
        private boolean reached;

        /** Terminal completion is checked before navigation or any other active-frame mutation. */
        void runFrame(Runnable activeFrame, Runnable stop) {
            // The race waiter can finish a tick before cancellation reaches the driving child.
            // A new sensor fault cannot revoke an endpoint already reached using valid evidence.
            if (reached) stop.run();
            else activeFrame.run();
        }

        void observe(PathFollower.Output output) {
            reached |= output.arrived();
        }

        boolean reached() {
            return reached;
        }

        void reset() {
            reached = false;
        }
    }

    /**
     * What to do when the robot is being asked to move and is not: something is in the way, most likely
     * another robot. Pushing harder at it gets nowhere and digs the wheels in, so after a moment the
     * robot backs straight off the way it came for a moment and then goes again - by which time the
     * follower is steering from where it now is, which is usually round whatever it was.
     *
     * <p>Plain arithmetic on what it is told, so a test can pin a robot and watch.
     */
    static final class Unstick {
        private static final double ASKED_MPS = 0.8;
        // A slow climb is still progress. Measure along the request, not lateral collision motion.
        private static final double MOVING_MPS = 0.04;
        private static final double BLOCKED_FOR_S = 0.6;
        private static final double BACK_OFF_FOR_S = 0.45;
        private static final double BACK_OFF_MPS = 1.0;

        private double lastX = Double.NaN;
        private double lastY = Double.NaN;
        private double lastTime = Double.NaN;
        private double speed = 0.0;
        private double slowSince = Double.NaN;
        private double backOffUntil = Double.NaN;
        private double backX;
        private double backY;
        private int timesBlocked = 0;

        void reset() {
            lastX = Double.NaN;
            slowSince = Double.NaN;
            backOffUntil = Double.NaN;
            speed = 0.0;
        }

        boolean backingOff() {
            return !Double.isNaN(backOffUntil);
        }

        int timesBlocked() {
            return timesBlocked;
        }

        /** The velocity to send: what was asked, or for a moment its opposite. */
        double[] adjust(double vx, double vy, double x, double y, double now, boolean meantToBeStill) {
            return adjust(vx, vy, x, y, now, meantToBeStill, false);
        }

        double[] adjust(double vx, double vy, double x, double y, double now,
                boolean meantToBeStill, boolean inCrossing) {
            double asked = Math.hypot(vx, vy);
            if (!Double.isNaN(lastX) && now > lastTime) {
                double measured = asked > 1e-9
                        ? ((x - lastX) * vx + (y - lastY) * vy) / asked / (now - lastTime)
                        : 0.0;
                speed += 0.3 * (measured - speed);
            }
            lastX = x;
            lastY = y;
            lastTime = now;
            if (meantToBeStill || inCrossing) {
                // Never reverse through a trench or bump, including a newly rearmed gate.
                // A persistent blockage still ends at the path's unchanged timeout.
                backOffUntil = Double.NaN;
                slowSince = Double.NaN;
                return new double[] {vx, vy};
            }
            if (backingOff()) {
                if (now < backOffUntil) {
                    return new double[] {backX, backY};
                }
                backOffUntil = Double.NaN;
                slowSince = Double.NaN;
            }
            if (asked < ASKED_MPS || speed > MOVING_MPS) {
                slowSince = Double.NaN;
                return new double[] {vx, vy};
            }
            if (Double.isNaN(slowSince)) {
                slowSince = now;
            } else if (now - slowSince > BLOCKED_FOR_S) {
                timesBlocked++;
                backX = -vx / asked * BACK_OFF_MPS;
                backY = -vy / asked * BACK_OFF_MPS;
                backOffUntil = now + BACK_OFF_FOR_S;
                return new double[] {backX, backY};
            }
            return new double[] {vx, vy};
        }
    }

    /** A blue point on Red: the field turned half a turn about its centre, as AllianceFlipUtil does a pose. */
    static PathPoint flipped(PathPoint blue) {
        Pose2d p = AllianceFlipUtil.flip(new Pose2d(blue.x(), blue.y(), Rotation2d.fromDegrees(blue.headingDeg())));
        return new PathPoint(p.getX(), p.getY(), p.getRotation().getDegrees(), blue.maxSpeedMps(), blue.gateM());
    }

    /** {@code AllianceFlipUtil.flip} always flips; gate it on the routine's own {@code red}, not RobotState. */
    private static Pose2d mirrored(Pose2d blue, BooleanSupplier red) {
        return red.getAsBoolean() ? AllianceFlipUtil.flip(blue) : blue;
    }

    private static Runnable requestAction(RobotRequest request, RobotManager robotManager) {
        return switch (request) {
            case HOME_DEPLOY -> robotManager::homeDeployRequest;
            case HOME_HOOD -> robotManager::homeShooterHoodRequest;
            // The intake rests pulled in until it is first used (Numbers sets that at start-up, for the
            // driver). An auto that intakes wants it out from then on: RobotManager does not shoot
            // with it in.
            case START_INTAKE -> () -> {
                robotManager.cancelStowDeployRequest();
                robotManager.startIntake();
            };
            case STOP_INTAKE -> robotManager::stopIntake;
            case STOW_INTAKE -> robotManager::stowDeployRequest;
            case WARMUP_SCORE -> robotManager::warmupScoreRequest;
            case PREPARE_SCORE -> () -> {
                // Once the path's clear marker and gyro permit scoring, ordinary compaction
                // may use the carriage. No crossing-only stow is requested by sweep returns.
                robotManager.cancelStowDeployRequest();
                robotManager.prepareScoreRequest();
            };
            case IDLE -> robotManager::idleRequest;
        };
    }

    // ============================================================================================
    // Public surface: one factory per routine, named and listable.
    // ============================================================================================

    /**
     * What a routine drives and asks: the swerve, RobotManager, the power manager (null: no power
     * requests), the alliance, the aimed shot (null: a plain wait of the longest shot), whether a
     * camera has placed the robot in the last few seconds (null: taken as yes), whether the intake is
     * fully in (null: taken as yes), and the aim for a shot on the move (null: shooting legs are driven
     * at the path's own heading).
     */
    public record AutoContext(
            SwerveSubsystem drive,
            RobotManager robotManager,
            PowerManager power,
            BooleanSupplier red,
            AimedShot aimedShot,
            BooleanSupplier poseIsFresh,
            BooleanSupplier intakeStowed,
            MovingAim movingAim,
            BooleanSupplier intakeBumpReady,
            Supplier<Pose2d> navigationPose,
            BooleanSupplier navigationUsable) {

        /** Compatibility: existing callers retain the native drivetrain navigation path. */
        public AutoContext(SwerveSubsystem drive, RobotManager robotManager, PowerManager power,
                BooleanSupplier red, AimedShot aimedShot, BooleanSupplier poseIsFresh,
                BooleanSupplier intakeStowed, MovingAim movingAim, BooleanSupplier intakeBumpReady) {
            this(drive, robotManager, power, red, aimedShot, poseIsFresh, intakeStowed,
                    movingAim, intakeBumpReady, null, null);
        }

        /** Compatibility: callers without a separate bump clearance retain exact stow everywhere. */
        public AutoContext(SwerveSubsystem drive, RobotManager robotManager, PowerManager power,
                BooleanSupplier red, AimedShot aimedShot, BooleanSupplier poseIsFresh,
                BooleanSupplier intakeStowed, MovingAim movingAim) {
            this(drive, robotManager, power, red, aimedShot, poseIsFresh, intakeStowed,
                    movingAim, intakeStowed);
        }

        /** A context with no word on the pose or the intake, and no aim on the move. */
        public AutoContext(SwerveSubsystem drive, RobotManager robotManager, PowerManager power,
                BooleanSupplier red, AimedShot aimedShot) {
            this(drive, robotManager, power, red, aimedShot, null, null, null);
        }
    }

    /**
     * The aim, for a shot taken while a path is followed: the path gives the velocity over the field
     * and the aim turns the robot and leads the shot by that velocity, as it does for a driver's sticks.
     */
    public interface MovingAim {
        /**
         * Drive at this field velocity (blue origin, m/s) with the aim turning the robot. False when
         * there is no aim this loop and the caller should drive as it would have.
         */
        boolean drive(double vxMps, double vyMps);

        /** Preserve an active shot's speed limit when the path must supply the heading. */
        default double[] limitTranslation(double vxMps, double vyMps) {
            return new double[] {vxMps, vyMps};
        }

        /** The shooting leg is over. */
        void end();
    }

    /**
     * A command that holds the robot where it is and lets the aim turn it onto the shot: for {@code
     * minSeconds}, then until the hopper has stopped shooting, and {@code maxSeconds} at most.
     */
    @FunctionalInterface
    public interface AimedShot {
        CatalystCommand shoot(double minSeconds, double maxSeconds);

        /** A {@link RoutineStep.PresetShot}; without one, an ordinary aimed shot. */
        default CatalystCommand presetShot(double minSeconds, double maxSeconds) {
            return shoot(minSeconds, maxSeconds);
        }

        /** As {@link #shoot(double, double)}, closing on {@code target} (field, blue origin; null: none). */
        default CatalystCommand shoot(double minSeconds, double maxSeconds,
                java.util.function.Supplier<org.wpilib.math.geometry.Translation2d> target) {
            return shoot(minSeconds, maxSeconds);
        }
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
        RIGHT_SPECIAL("Right special", RIGHT_SPECIAL_START, AutoRoutines::rightSpecial),
        LEFT_DEEP("Left deep 2-sweep", SWEEP_LEFT_START,
                ctx -> trenchBump(ctx, false, true, "Left deep 2-sweep")),
        RIGHT_DEEP("Right deep 2-sweep", SWEEP_RIGHT_START,
                ctx -> trenchBump(ctx, true, true, "Right deep 2-sweep")),
        LEFT_DEEP_ONE_PASS("Left deep 1-pass", SWEEP_LEFT_START,
                ctx -> onePass(ctx, false, true, "Left deep 1-pass")),
        RIGHT_DEEP_ONE_PASS("Right deep 1-pass", SWEEP_RIGHT_START,
                ctx -> onePass(ctx, true, true, "Right deep 1-pass")),
        LEFT_TRENCH_PRELOAD("Left trench preload 1-pass", PRELOAD_LEFT_START,
                ctx -> trenchPreload(ctx, false, "Left trench preload 1-pass")),
        RIGHT_TRENCH_PRELOAD("Right trench preload 1-pass", PRELOAD_RIGHT_START,
                ctx -> trenchPreload(ctx, true, "Right trench preload 1-pass")),
        LEFT_DOLPHIN("Left Dolphin buddy 2-sweep", SWEEP_LEFT_START,
                ctx -> dolphin(ctx, false, "Left Dolphin buddy 2-sweep")),
        RIGHT_DOLPHIN("Right Dolphin buddy 2-sweep", SWEEP_RIGHT_START,
                ctx -> dolphin(ctx, true, "Right Dolphin buddy 2-sweep")),
        // Right only: the side it runs on with this partner. The Left mirror is drawn and route-tested
        // (SweepPathsTest) but its full-robot sim has not passed, so it is not offered.
        RIGHT_BUMP_START("Right bump start 1-pass", BUMP_RIGHT_START,
                ctx -> bumpStart(ctx, true, "Right bump start 1-pass")),
        LEFT_WIDE_DASH("Left trench dip 1-pass", WIDE_DASH_LEFT_START,
                ctx -> wideDash(ctx, false, "Left trench dip 1-pass")),
        RIGHT_WIDE_DASH("Right trench dip 1-pass", WIDE_DASH_RIGHT_START,
                ctx -> wideDash(ctx, true, "Right trench dip 1-pass")),
        LEFT_DISRUPTOR("Left trench disruptor", SWEEP_LEFT_START, ctx -> disruptor(ctx, false)),
        RIGHT_DISRUPTOR("Right trench disruptor", SWEEP_RIGHT_START, ctx -> disruptor(ctx, true));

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

    /** One of the four sweep routines: trench out, two sweeps toward the middle, bump in to shoot. */
    public static CatalystCommand trenchBump(AutoContext ctx, boolean right, boolean deep, String label) {
        configureField();
        return toCommand(trenchBumpSteps(right, deep), ctx).withName(label);
    }

    public static CatalystCommand onePass(AutoContext ctx, boolean right, boolean deep, String label) {
        configureField();
        return toCommand(onePassSteps(right, deep), ctx).withName(label);
    }

    public static CatalystCommand rightSpecial(AutoContext ctx) {
        configureField();
        return toCommand(rightSpecialSteps(), ctx).withName(Routine.RIGHT_SPECIAL.label);
    }
}
