package frc.robot.autos;

import frc.lib.catalyst.command.CatalystCommand;
import frc.lib.catalyst.command.Commands;
import frc.lib.catalyst.logging.CatalystLog;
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

    // --- Trench out, bump in: two sweeps of the neutral-zone Fuel toward the middle (5805's own) -----
    //
    // Four routines: left and right, each shallow or deep. Out through the trench, where the floor is
    // flat and the wheels keep their count, so the robot knows where it is when it reaches the Fuel.
    // Back over the bump, the short way to the shot, where the count may slip - and then the shooter's
    // camera, which faces the hub from there, puts it right.
    //
    // Left is the depot side: the blue driver's left, high y. Right is the outpost side and is the left
    // path reflected across the field's long centre line, point for point.
    //
    // The robot goes through the trench BACKWARDS. The one camera is on the back, and each trench has
    // a tag hung in its middle facing our zone (23 on the depot side, 28 on the outpost side, 0.89 m
    // up): backing in, the camera looks straight at it the whole way to the mouth, so the robot is
    // placed by a tag as it lines up for the narrowest place on its route, at the start and again on
    // the second pass. Sideways-on, as 581 start, the camera faces the guardrail and sees nothing.
    //
    // The numbers the points are built from (RebuiltField, the 2026 welded layout):
    //   trench, bump and hub share x = 4.626; a trench runs x 4.03 to 5.22 and is 1.243 m wide
    //   the depot trench is y 6.826 to 8.069; the barrier beside it y 6.521 to 6.826; the bump y 4.667 to 6.521
    //   the Fuel in the neutral zone lies x 7.36 to 9.18, y 1.42 to 6.65, the field's middle at y 4.03
    //   Numbers over its bumpers is 0.864 long by 0.902 wide, and the intake reaches 0.17 past the front

    /**
     * The trench's line: the middle of its width, 17 cm clear of the guardrail and of the trench's inner
     * side for a robot going through end-on over its bumpers. The intake is in whenever the robot is
     * under it: out, it would be pointing back down the trench.
     */
    private static final double TRENCH_Y = 7.45;

    /**
     * Where the robot is set down: in our zone at the trench's mouth, its back to the trench and its
     * back bumper over the starting line. From here the camera is 0.67 m from the trench's tag, which
     * sits near the top of its picture. A camera that sees it places the robot wherever it really was
     * set down; without one this is the pose it is given.
     */
    private static final double START_X = 3.60;

    /** The first point past the trench: the turn toward the Fuel starts here, and the intake comes out. */
    private static final double TRENCH_EXIT_X = 5.75;

    /** The point of each outward path where the robot is clear of the trench and the intake comes out. */
    private static final int INTAKE_OUT_AT_SWEEP_1 = 2;
    private static final int INTAKE_OUT_AT_SWEEP_2 = 5;

    /** The bump is crossed square on, front first, 13 cm toward the hub from its centre as 581 does. */
    private static final double BUMP_Y = 5.464;

    /** Where it shoots from: 581's spot behind the bump, 2.2 m from the hub. */
    private static final double SHOT_X = 2.964;

    /** The heading there that puts the shooter, on the back, on the hub: the aim then has little to do. */
    private static final double SHOT_HEADING_DEG = 139.0;

    /** How near the trench's line the robot must be, and (PathFollower) square, before it goes in. */
    private static final double TRENCH_GATE_M = 0.10;

    /** The same for a bump, which is twice the robot's width. */
    private static final double BUMP_GATE_M = 0.30;

    /**
     * The second sweep is only begun this early in auto. It takes about 8 s out and back and 2 s to
     * shoot, so started later than this it ends with the robot out in the Fuel, holding what it picked
     * up, when teleop begins - which is not a bad place to be, but the Fuel already in the hopper from
     * a first sweep that ran long is better spent shooting.
     */
    private static final double SWEEP_2_LATEST_START_S = 11.0;

    private static final double TRENCH_SPEED = 2.5;
    private static final double OPEN_SPEED = 3.2;
    private static final double SWEEP_SPEED = 2.0;
    private static final double BUMP_SPEED = 1.8;

    /**
     * The shape of a sweep: a swoop, not a lane.
     *
     * <p>Out of the trench the robot turns left at once, until its intake faces the middle of the
     * field and the Fuel. It goes into the Fuel intake first on that diagonal, and keeps turning as it
     * goes: round through square-on at the swoop's deepest point and on until the intake is facing back
     * toward our own side, so what it has not swallowed is herded our way rather than pushed over the
     * centre line. The intake leads the whole way and the heading never stops turning - one arc, the
     * way a driver would do it. (5805's coach, 2026-10-07, after three versions that held one angle
     * down a straight lane: "super robotic".)
     *
     * @param apexX how far from our wall the swoop's deepest point is
     * @param reach how wide the arc is: how far back toward our wall it starts and ends
     */
    record Sweep(double apexX, double reach) {
        /**
         * On our side of the centre line throughout: at the deepest point the robot is square to the
         * line with its near side 27 cm short of it. G403 penalises a robot over that line in auto.
         */
        static final Sweep SHALLOW = new Sweep(7.55, 0.50);

        /**
         * Further in: the robot's centre comes within 17 cm of the centre line and about half of it
         * crosses, a little less than 5805's deep sweeps did (deepleftCycle1 reached x 8.43). For an
         * event that does not keep G403, or a team that accepts it.
         */
        static final Sweep DEEP = new Sweep(8.10, 0.90);

        /** The four points of the swoop whose deepest point is at {@code apexY}, in the order driven. */
        List<PathPoint> arc(double apexY) {
            return List.of(
                    // In: the intake leading, pointed at the middle of the field.
                    new PathPoint(apexX - reach, apexY + 0.75, ENTRY_DEG, SWEEP_SPEED),
                    // The deepest point: square to the centre line, going along it.
                    new PathPoint(apexX, apexY, -90, SWEEP_SPEED),
                    // And out again toward our side, still turning.
                    new PathPoint(apexX - 0.4 * reach, apexY - 0.65, -125, SWEEP_SPEED),
                    new PathPoint(apexX - 1.2 * reach, apexY - 1.00, EXIT_DEG, SWEEP_SPEED));
        }
    }

    /** The intake's heading as it goes into the Fuel: at the middle of the field. */
    private static final double ENTRY_DEG = -55;

    /** And as it leaves: back toward our side, most of the way to the heading the bump is crossed at. */
    private static final double EXIT_DEG = -150;

    /**
     * How far across the field each swoop's deepest point is. The first is in the Fuel nearest the
     * trench; the second carries on toward the field's middle (y 4.03): "two sweeps to the middle".
     */
    private static final double SWEEP_1_APEX_Y = 5.95;
    private static final double SWEEP_2_APEX_Y = 4.80;

    private static final Pose2d SWEEP_LEFT_START = new Pose2d(START_X, TRENCH_Y, Rotation2d.fromDegrees(180));
    private static final Pose2d SWEEP_RIGHT_START =
            new Pose2d(START_X, RebuiltField.FIELD_WIDTH_Y - TRENCH_Y, Rotation2d.fromDegrees(180));

    private static List<PathPoint> joined(List<PathPoint> lead, List<PathPoint> arc) {
        List<PathPoint> all = new ArrayList<>(lead);
        all.addAll(arc);
        return List.copyOf(all);
    }

    /** Start, backwards through the trench, turn left at once to face the Fuel, and the first swoop. */
    static List<PathPoint> trenchBumpLeftSweep1(Sweep sweep) {
        return joined(List.of(
                new PathPoint(START_X, TRENCH_Y, 180, TRENCH_SPEED),
                // Clear of the trench: from here the turn to the left begins.
                new PathPoint(TRENCH_EXIT_X, TRENCH_Y, 180, TRENCH_SPEED),
                // A robot length on before the intake comes out: put out at the trench's lip it would
                // reach back at the barrier beside the trench as the robot drops toward the Fuel.
                new PathPoint(6.20, 7.30, -165, 2.4)),
                sweep.arc(SWEEP_1_APEX_Y));
    }

    /** From where a swoop ended: square up to the bump, over it front first, and to the shot. */
    static List<PathPoint> trenchBumpLeftReturn(Sweep sweep, double apexY) {
        PathPoint end = sweep.arc(apexY).get(3);
        List<PathPoint> back = new ArrayList<>();
        back.add(end);
        if (end.y() < BUMP_Y - 1.0) {
            // The second swoop ends well below the bump's line: come up to it before squaring on.
            back.add(new PathPoint(6.50, end.y() + (BUMP_Y - end.y()) * 0.55, -170, OPEN_SPEED));
        }
        back.add(new PathPoint(6.00, BUMP_Y, -180, OPEN_SPEED));
        // The bump's edge: not onto it until square and within its width. It is 1.85 m wide and the
        // robot 0.9, so the gate is loose - but a robot knocked sideways out in the Fuel must not climb
        // it at an angle or half on the barrier.
        back.add(new PathPoint(5.35, BUMP_Y, -180, BUMP_SPEED).gated(BUMP_GATE_M));
        back.add(new PathPoint(3.90, BUMP_Y, -180, BUMP_SPEED));
        back.add(new PathPoint(SHOT_X, BUMP_Y, SHOT_HEADING_DEG, 2.0));
        return List.copyOf(back);
    }

    /**
     * From the shot: across to the trench's line with the back, and the camera, turned to the trench,
     * backwards through it, down beside the Fuel the first swoop took, and the second swoop. The turn
     * from the shot is 41 degrees, and the trench's tag is in the camera's view from the first metre.
     */
    static List<PathPoint> trenchBumpLeftSweep2(Sweep sweep) {
        return joined(List.of(
                new PathPoint(SHOT_X, BUMP_Y, SHOT_HEADING_DEG, OPEN_SPEED),
                new PathPoint(2.90, 6.75, 178, 2.2),
                // Onto the trench's line at a shallow angle and a robot length before its mouth, so it
                // enters straight.
                new PathPoint(3.05, 7.38, 180, 1.4),
                // The trench's mouth: not into it until on its line, square, and the intake tucked in.
                new PathPoint(3.45, TRENCH_Y, 180, 1.8).gated(TRENCH_GATE_M),
                new PathPoint(TRENCH_EXIT_X, TRENCH_Y, 180, TRENCH_SPEED),
                // Clear of the trench and already turning before the intake comes out: this path drops
                // toward the Fuel past the barrier beside the trench, and an intake put out at the
                // trench's lip would reach back at it.
                new PathPoint(6.20, 7.30, -165, OPEN_SPEED),
                new PathPoint(6.45, 6.50, -100, 2.6)),
                sweep.arc(SWEEP_2_APEX_Y));
    }

    /**
     * The second sweep's other way out: over the bump, backwards, and straight into the second swoop.
     * The trench has 17 cm to spare each side and the bump 47, so this is the way out when no camera
     * has placed the robot since it last crossed the bump - a pose the wheels alone have kept.
     */
    static List<PathPoint> trenchBumpLeftSweep2OverBump(Sweep sweep) {
        return joined(List.of(
                new PathPoint(SHOT_X, BUMP_Y, SHOT_HEADING_DEG, 2.0),
                new PathPoint(3.90, BUMP_Y, -180, BUMP_SPEED).gated(BUMP_GATE_M),
                new PathPoint(5.35, BUMP_Y, -180, BUMP_SPEED),
                new PathPoint(6.20, 5.70, -110, 2.2)),
                sweep.arc(SWEEP_2_APEX_Y));
    }

    /** Where the intake comes out on that path: past the bump. */
    private static final int INTAKE_OUT_AT_SWEEP_2_OVER_BUMP = 3;

    static List<PathPoint> mirrored(List<PathPoint> left) {
        return left.stream().map(PathPoint::mirroredAcrossField).toList();
    }

    /** Where the intake comes out on each outward path: the index of the point just past the trench. */
    static int[] trenchBumpIntakeOutAt() {
        return new int[] {INTAKE_OUT_AT_SWEEP_1, INTAKE_OUT_AT_SWEEP_2, INTAKE_OUT_AT_SWEEP_2_OVER_BUMP};
    }

    /**
     * Every path of a trench-and-bump routine, in the order it is driven, and last the second sweep's
     * other way out; {@code right} for the outpost side, {@code deep} for the lane at the centre line.
     */
    static List<List<PathPoint>> trenchBumpPaths(boolean right, boolean deep) {
        Sweep sweep = deep ? Sweep.DEEP : Sweep.SHALLOW;
        List<List<PathPoint>> left = List.of(
                trenchBumpLeftSweep1(sweep), trenchBumpLeftReturn(sweep, SWEEP_1_APEX_Y),
                trenchBumpLeftSweep2(sweep), trenchBumpLeftReturn(sweep, SWEEP_2_APEX_Y),
                trenchBumpLeftSweep2OverBump(sweep));
        return right ? left.stream().map(AutoRoutines::mirrored).toList() : left;
    }

    private static final double PATH_TIMEOUT_S = 7.0;

    /**
     * Trench out, bump in, twice. The intake comes out as the robot leaves the trench and runs down the
     * lane; it stops as the lane ends, the shooter warms up on the way back, and the shot is aimed from
     * behind the bump. The second shot is the last thing in the routine, so if the clock runs out it is
     * the shot that is cut short and never the driving.
     */
    static List<RoutineStep> trenchBumpSteps(boolean right, boolean deep) {
        List<List<PathPoint>> p = trenchBumpPaths(right, deep);
        List<RoutineStep> steps = new ArrayList<>();
        steps.add(new RoutineStep.Request(RobotRequest.HOME_DEPLOY));
        steps.add(new RoutineStep.Request(RobotRequest.HOME_HOOD));
        steps.addAll(sweepCycle("Sweep 1",
                new RoutineStep.DrivePath("Sweep 1 out", p.get(0), PATH_TIMEOUT_S, INTAKE_OUT_AT_SWEEP_1,
                        RobotRequest.START_INTAKE),
                p.get(1), PowerState.AUTO_FIRST_SEGMENT));
        // The second sweep: only with the time for it, through the trench only on a pose a camera has
        // just placed (it has: the robot shot with its back, and the camera, to the hub) and over the
        // bump otherwise.
        steps.add(new RoutineStep.OnlyIfBefore(SWEEP_2_LATEST_START_S, sweepCycle("Sweep 2",
                new RoutineStep.DrivePathEither(
                        new RoutineStep.DrivePath("Sweep 2 out by the trench", p.get(2), PATH_TIMEOUT_S,
                                INTAKE_OUT_AT_SWEEP_2, RobotRequest.START_INTAKE),
                        new RoutineStep.DrivePath("Sweep 2 out over the bump", p.get(4), PATH_TIMEOUT_S,
                                INTAKE_OUT_AT_SWEEP_2_OVER_BUMP, RobotRequest.START_INTAKE)),
                p.get(3), PowerState.PRIORITIZE_INTAKE)));
        return List.copyOf(steps);
    }

    private static List<RoutineStep> sweepCycle(
            String label, RoutineStep out, List<PathPoint> back, PowerState intakePower) {
        return List.of(
                new RoutineStep.Power(intakePower),
                out,
                new RoutineStep.Request(RobotRequest.STOP_INTAKE),
                new RoutineStep.Request(RobotRequest.WARMUP_SCORE),
                new RoutineStep.DrivePath(label + " back", back, PATH_TIMEOUT_S),
                new RoutineStep.Request(RobotRequest.PREPARE_SCORE),
                new RoutineStep.AimedShot(SHOT_MIN_S, SHOT_MAX_S),
                new RoutineStep.Request(RobotRequest.IDLE));
    }

    /** DoNothingAuto's own starting point is already blue in 581's source: {@code Point.ofBlue(kZero)}. */
    private static final Pose2d DO_NOTHING_START = Pose2d.kZero;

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
        double[] startedAt = {Double.NaN};
        List<Command> commands = new ArrayList<>();
        commands.add(Commands.runOnce(() -> startedAt[0] = org.wpilib.system.Timer.getTimestamp())
                .withName("Start the routine's clock"));
        commands.addAll(toCommands(steps, ctx, startedAt));
        return Commands.sequence(commands.toArray(Command[]::new));
    }

    private static List<Command> toCommands(List<RoutineStep> steps, AutoContext ctx, double[] startedAt) {
        List<Command> commands = new ArrayList<>();
        for (RoutineStep step : steps) {
            commands.add(
                    switch (step) {
                        case RoutineStep.DriveTo d -> driveCommand(d, ctx.drive(), ctx.red());
                        case RoutineStep.DrivePath p -> pathCommand(p, ctx);
                        case RoutineStep.DrivePathEither e -> Commands.either(
                                        pathCommand(e.whenPoseIsFresh(), ctx),
                                        pathCommand(e.otherwise(), ctx),
                                        () -> {
                                            boolean fresh = ctx.poseIsFresh() == null || ctx.poseIsFresh().getAsBoolean();
                                            CatalystLog.log("Numbers/Auto/Chose",
                                                    (fresh ? e.whenPoseIsFresh() : e.otherwise()).label());
                                            return fresh;
                                        })
                                .withName(e.whenPoseIsFresh().label() + " or " + e.otherwise().label());
                        case RoutineStep.OnlyIfBefore o -> Commands.either(
                                        Commands.sequence(toCommands(o.steps(), ctx, startedAt).toArray(Command[]::new)),
                                        Commands.runOnce(() -> CatalystLog.log("Numbers/Auto/Skipped",
                                                "no time left for the rest: " + String.format("%.1f",
                                                        org.wpilib.system.Timer.getTimestamp() - startedAt[0]) + " s gone")),
                                        () -> org.wpilib.system.Timer.getTimestamp() - startedAt[0] < o.beforeSeconds())
                                .withName("Only before " + o.beforeSeconds() + " s");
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
        return commands;
    }

    private static CatalystCommand driveCommand(RoutineStep.DriveTo step, SwerveSubsystem drive, BooleanSupplier red) {
        return drive.driveToPose(() -> mirrored(step.blueTarget(), red), TRANSLATION_KP, POSE_TOLERANCE_M)
                .withTimeout(step.timeoutSeconds())
                .withName(step.label());
    }

    /** How hard the heading is pulled to the path's, and the most it may turn, while a path is followed. */
    private static final double PATH_HEADING_KP = 5.0;
    private static final double PATH_MAX_TURN_RADPS = 4.5;

    /**
     * Follow a path with {@link PathFollower}. The points are mirrored for Red as the leg starts, so one
     * built before the alliance was known still drives the right way.
     */
    private static CatalystCommand pathCommand(RoutineStep.DrivePath step, AutoContext ctx) {
        SwerveSubsystem drive = ctx.drive();
        BooleanSupplier red = ctx.red();
        PathFollower[] follower = new PathFollower[1];
        double[] last = new double[1];
        boolean[] arrived = new boolean[1];
        boolean[] asked = new boolean[1];
        Unstick unstick = new Unstick();
        return drive.run(() -> {
                    double now = org.wpilib.system.Timer.getTimestamp();
                    double dt = Math.clamp(now - last[0], 0.0, 0.1);
                    last[0] = now;
                    Pose2d pose = drive.getPose();
                    // Into a trench only with the intake tucked in: out, it reaches past the bumper,
                    // and after a shot it is still on its way back.
                    boolean tucked = ctx.intakeStowed() == null || ctx.intakeStowed().getAsBoolean();
                    PathFollower.Output out = follower[0].update(
                            pose.getX(), pose.getY(), pose.getRotation().getDegrees(), dt, tucked);
                    CatalystLog.log("Numbers/Auto/IntakeTucked", tucked);
                    double error = Math.toRadians(
                            Math.IEEEremainder(out.headingDeg() - pose.getRotation().getDegrees(), 360.0));
                    double turn = Math.clamp(PATH_HEADING_KP * error, -PATH_MAX_TURN_RADPS, PATH_MAX_TURN_RADPS);
                    arrived[0] = out.arrived();
                    if (!asked[0] && step.request() != null
                            && out.progressM() >= follower[0].distanceAt(step.requestAtPoint())) {
                        asked[0] = true;
                        requestAction(step.request(), ctx.robotManager()).run();
                    }
                    double[] v = unstick.adjust(out.vx(), out.vy(), pose.getX(), pose.getY(), now, out.holdingAtGate());
                    CatalystLog.log("Numbers/Auto/Path", step.label());
                    CatalystLog.log("Numbers/Auto/OffPathM", out.offPathM());
                    CatalystLog.log("Numbers/Auto/Rejoining", out.rejoining());
                    CatalystLog.log("Numbers/Auto/HoldingAtGate", out.holdingAtGate());
                    CatalystLog.log("Numbers/Auto/BackingOff", unstick.backingOff());
                    CatalystLog.log("Numbers/Auto/TimesBlocked", (long) unstick.timesBlocked());
                    drive.driveFieldAbsolute(v[0], v[1], turn);
                })
                .beforeStarting(() -> {
                    boolean flip = red.getAsBoolean();
                    List<PathPoint> points = step.bluePoints().stream()
                            .map(p -> flip ? flipped(p) : p)
                            .toList();
                    follower[0] = new PathFollower(points, PathFollower.Limits.DEFAULT);
                    last[0] = org.wpilib.system.Timer.getTimestamp();
                    arrived[0] = false;
                    asked[0] = false;
                    unstick.reset();
                })
                .untilTrue(() -> arrived[0])
                .finallyDo(interrupted -> drive.driveFieldAbsolute(0, 0, 0))
                .withTimeout(step.timeoutSeconds())
                .withName(step.label());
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
        private static final double MOVING_MPS = 0.15;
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
            if (!Double.isNaN(lastX) && now > lastTime) {
                double measured = Math.hypot(x - lastX, y - lastY) / (now - lastTime);
                speed += 0.3 * (measured - speed);
            }
            lastX = x;
            lastY = y;
            lastTime = now;
            if (backingOff()) {
                if (now < backOffUntil) {
                    return new double[] {backX, backY};
                }
                backOffUntil = Double.NaN;
                slowSince = Double.NaN;
            }
            double asked = Math.hypot(vx, vy);
            if (meantToBeStill || asked < ASKED_MPS || speed > MOVING_MPS) {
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
     * requests), the alliance, the aimed shot (null: a plain wait of the longest shot), whether a
     * camera has placed the robot in the last few seconds (null: taken as yes), and whether the intake
     * is fully in (null: taken as yes).
     */
    public record AutoContext(
            SwerveSubsystem drive,
            RobotManager robotManager,
            PowerManager power,
            BooleanSupplier red,
            AimedShot aimedShot,
            BooleanSupplier poseIsFresh,
            BooleanSupplier intakeStowed) {

        /** A context with no word on the pose or the intake: fresh, and tucked in. */
        public AutoContext(SwerveSubsystem drive, RobotManager robotManager, PowerManager power,
                BooleanSupplier red, AimedShot aimedShot) {
            this(drive, robotManager, power, red, aimedShot, null, null);
        }
    }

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
        RIGHT_SPECIAL("Right special", RIGHT_SPECIAL_START, AutoRoutines::rightSpecial),
        LEFT_SHALLOW("Left shallow 2-sweep", SWEEP_LEFT_START,
                ctx -> trenchBump(ctx, false, false, "Left shallow 2-sweep")),
        LEFT_DEEP("Left deep 2-sweep", SWEEP_LEFT_START,
                ctx -> trenchBump(ctx, false, true, "Left deep 2-sweep")),
        RIGHT_SHALLOW("Right shallow 2-sweep", SWEEP_RIGHT_START,
                ctx -> trenchBump(ctx, true, false, "Right shallow 2-sweep")),
        RIGHT_DEEP("Right deep 2-sweep", SWEEP_RIGHT_START,
                ctx -> trenchBump(ctx, true, true, "Right deep 2-sweep"));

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

    public static CatalystCommand rightSpecial(AutoContext ctx) {
        configureField();
        return toCommand(rightSpecialSteps(), ctx).withName(Routine.RIGHT_SPECIAL.label);
    }
}
