package frc.robot.autos;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.Numbers;
import frc.robot.NumbersAutoTestFixture;
import frc.robot.managers.RobotManagerState;
import frc.robot.power.PowerManager;
import frc.robot.power.PowerState;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.*;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/** Command lifecycle checks with the HAL clock advanced explicitly, not wall-clock sleeps. */
class AutoDeadlineSimTest {
    private static Numbers robot;
    private boolean aimEnded;
    private int aimCalls;
    private int fallbackLimitCalls;
    private double pitchDeg;
    private PowerManager power;

    @BeforeAll
    static void setup() throws Exception {
        assertTrue(HAL.initialize());
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
        DriverStationSim.notifyNewData();
        Thread.sleep(100);
        robot = NumbersAutoTestFixture.create();
    }

    @BeforeEach
    void start() {
        Scheduler.getDefault().cancelAll();
        robot.robotManager.setAutoWarmup(() -> false);
        robot.robotManager.stopIntake();
        robot.robotManager.stopEject();
        robot.robotManager.idleRequest();
        SimHooks.pauseTiming();
        aimEnded = false;
        aimCalls = 0;
        fallbackLimitCalls = 0;
        pitchDeg = 0;
        power = new PowerManager(Map.of(), Runnable::run);
        robot.robotManager.setPowerManager(power);
        robot.robotManager.setChassisInclination(() -> pitchDeg, () -> 0);
        robot.robotManager.periodic();
    }

    @AfterEach
    void finish() {
        Scheduler.getDefault().cancelAll();
        robot.robotManager.setPowerManager(robot.power);
        robot.robotManager.setChassisInclination(() -> 0, () -> 0);
        SimHooks.resumeTiming();
    }

    private AutoRoutines.AutoContext context() {
        return new AutoRoutines.AutoContext(robot.drive, robot.robotManager, power, () -> false,
                null, () -> true, () -> false, new AutoRoutines.MovingAim() {
                    @Override public boolean drive(double vx, double vy) { aimCalls++; return false; }
                    @Override public double[] limitTranslation(double vx, double vy) {
                        fallbackLimitCalls++;
                        return new double[] {vx, vy};
                    }
                    @Override public void end() { aimEnded = true; }
                });
    }

    private double run(Command command, double maximumS) {
        if (!Scheduler.getDefault().isScheduledOrRunning(command)) {
            Scheduler.getDefault().schedule(command);
        }
        double began = Timer.getTimestamp();
        do {
            SimHooks.stepTimingAsync(.02);
            Scheduler.getDefault().run();
            robot.robotManager.periodic();
            robot.hopperManager.periodic();
        } while (Scheduler.getDefault().isScheduledOrRunning(command)
                && Timer.getTimestamp() - began < maximumS);
        return Timer.getTimestamp() - began;
    }

    private void assertStopped(Command command) {
        assertFalse(Scheduler.getDefault().isScheduledOrRunning(command));
        assertTrue(aimEnded);
        assertEquals(RobotManagerState.IDLE, robot.robotManager.getState());
        assertFalse(robot.hopperManager.isIntaking());
    }

    private void assertNativeDriveStopped() {
        // Native swerve updates the state snapshot on its own thread after setControl returns.
        // Poll for at most 100 ms; the final assertion still checks all four actual module targets.
        for (int attempt = 0; attempt < 20; attempt++) {
            boolean allStopped = true;
            for (var module : robot.drivetrain.getState().ModuleTargets) {
                allStopped &= Math.abs(module.velocity) <= 1e-9;
            }
            if (allStopped) return;
            SimHooks.stepTimingAsync(.005);
            try {
                Thread.sleep(5);
            } catch (InterruptedException ex) {
                Thread.currentThread().interrupt();
                fail(ex);
            }
        }
        for (var module : robot.drivetrain.getState().ModuleTargets) {
            assertEquals(0, module.velocity, 1e-9, "native drive targets must settle to zero");
        }
    }

    @Test
    void centerAutoCannotMoveOrShootUntilTuckedAndAbortsAnUnfinishedStow() {
        robot.drive.resetPose(AutoRoutines.centerStart(false));
        int[] shots = {0};
        var ctx = new AutoRoutines.AutoContext(robot.drive, robot.robotManager, power, () -> false,
                (min, max) -> frc.lib.catalyst.command.Commands.waitSeconds(30)
                        .beforeStarting(() -> shots[0]++),
                () -> true, () -> false, context().movingAim());
        Command command = AutoRoutines.centerBackAndShoot(ctx, () -> true);
        run(command, 1.0);
        assertEquals(0, shots[0]);
        assertNativeDriveStopped();
        double elapsed = run(command, 4.0);
        assertTrue(elapsed < 2.2, "remaining stow bound " + elapsed);
        assertEquals(0, shots[0]);
        assertStopped(command);
    }

    @Test
    void teleopExitAndCenterStartupClearRetainedEjectBeforeStowAndShooting() {
        Command previousDefault = robot.drive.getDefaultCommand();
        try {
        robot.robotManager.requestEject();
        robot.hopperManager.periodic();
        assertEquals(frc.robot.managers.HopperManagerState.EJECTING,
                robot.hopperManager.getState(), "the prior held eject is actually active");
        NumbersAutoTestFixture.endTeleop(robot);
        robot.hopperManager.periodic();
        assertNotEquals(frc.robot.managers.HopperManagerState.EJECTING,
                robot.hopperManager.getState(), "leaving Drive releases the held eject intent");
        // Keep native Idle from overwriting cleanup's explicit zero before its snapshot publishes.
        robot.drive.setDefaultCommand(robot.drive.idleCommand());

        // Also exercise Center's own boundary, independently of mode-exit cleanup.
        robot.robotManager.requestEject();
        robot.hopperManager.periodic();
        assertEquals(frc.robot.managers.HopperManagerState.EJECTING,
                robot.hopperManager.getState());
        robot.drive.resetPose(AutoRoutines.centerStart(false));
        boolean[] tucked = {false};
        int[] shots = {0};
        var ctx = new AutoRoutines.AutoContext(robot.drive, robot.robotManager, power, () -> false,
                (min, max) -> frc.lib.catalyst.command.Commands.waitSeconds(30)
                        .beforeStarting(() -> shots[0]++),
                () -> true, () -> tucked[0], context().movingAim());
        Command command = AutoRoutines.centerBackAndShoot(ctx, () -> true);
        run(command, .2);
        assertTrue(robot.hopperManager.operatorWantsStow());
        assertEquals(frc.robot.managers.HopperManagerState.IDLE_STOWED,
                robot.hopperManager.getState(), "eject no longer outranks Center's stow");
        assertEquals(0, shots[0], "the actual tuck gate is still mandatory");
        assertNativeDriveStopped();

        // Deterministic attitude/tuck and accepted-pose inputs exercise the existing handover.
        tucked[0] = true;
        run(command, .2);
        robot.drive.resetPose(new org.wpilib.math.geometry.Pose2d(3.05,
                AutoRoutines.centerStart(false).getY(),
                org.wpilib.math.geometry.Rotation2d.fromDegrees(180)));
        run(command, .5);
        assertEquals(1, shots[0], "Center reaches its ordinary guarded-shot callback after retreat");

        // Active PREPARE_SCORE correctly outranks eject. End that intent before deliberately
        // dirtying the eject latch, while the Center coroutine's shot callback is still running.
        robot.robotManager.idleRequest();
        robot.robotManager.requestEject();
        robot.robotManager.periodic();
        robot.hopperManager.periodic();
        assertEquals(frc.robot.managers.HopperManagerState.EJECTING,
                robot.hopperManager.getState());
        Scheduler.getDefault().cancel(command);
        for (int step = 0; step < 10 && Scheduler.getDefault().isScheduledOrRunning(command); step++) {
            SimHooks.stepTimingAsync(.02);
            Scheduler.getDefault().run();
        }
        robot.robotManager.periodic();
        robot.hopperManager.periodic();
        assertStopped(command);
        assertNotEquals(frc.robot.managers.HopperManagerState.EJECTING,
                robot.hopperManager.getState(), "Center cleanup also releases a retained eject");
        assertNativeDriveStopped();
        } finally {
            robot.drive.setDefaultCommand(previousDefault);
        }
    }

    @Test
    void genericAutoClearsRetainedIntakeAndEjectThenReissuesItsAuthoredStartup() {
        for (RobotRequest startup : List.of(RobotRequest.STOW_INTAKE, RobotRequest.START_INTAKE)) {
            robot.robotManager.idleRequest();
            robot.robotManager.startIntake();
            robot.robotManager.requestEject();
            robot.robotManager.periodic();
            robot.hopperManager.periodic();
            assertEquals(frc.robot.managers.HopperManagerState.EJECTING, robot.hopperManager.getState(),
                    "establish an actual retained eject, not merely a mock request");
            Command command = AutoRoutines.toCommand(List.of(new RoutineStep.Request(startup),
                    new RoutineStep.WaitSeconds(30)), context());
            run(command, .2);
            if (startup == RobotRequest.STOW_INTAKE) {
                assertEquals(frc.robot.managers.HopperManagerState.IDLE_STOWED, robot.hopperManager.getState(),
                        "old intake/eject no longer outrank authored stow");
            } else {
                assertTrue(robot.hopperManager.isIntaking(), "authored START_INTAKE is reissued after cleanup");
            }
            // Deliberately dirty the eject while the auto coroutine is alive; its end boundary
            // must clear this too, rather than relying solely on a teleop mode-change callback.
            robot.robotManager.requestEject();
            robot.robotManager.periodic();
            robot.hopperManager.periodic();
            assertEquals(frc.robot.managers.HopperManagerState.EJECTING, robot.hopperManager.getState());
            Scheduler.getDefault().cancel(command);
            for (int step = 0; step < 10 && Scheduler.getDefault().isScheduledOrRunning(command); step++) {
                SimHooks.stepTimingAsync(.02);
                Scheduler.getDefault().run();
            }
            robot.robotManager.periodic();
            robot.hopperManager.periodic();
            assertStopped(command);
            assertNotEquals(frc.robot.managers.HopperManagerState.EJECTING, robot.hopperManager.getState());
        }
    }

    private List<RoutineStep> adaptiveFirstThenSecond(double travelSeconds) {
        var first = new RoutineStep.AimedShot(AutoRoutines.FIRST_VOLLEY_MIN_S, AutoRoutines.trenchBumpShotFinishSeconds(0, true));
        return List.of(new RoutineStep.WaitSeconds(travelSeconds),
                new RoutineStep.AimedShotEither(first, first),
                new RoutineStep.OnlyIfBefore(AutoRoutines.AUTO_DEADLINE_S - AutoRoutines.SWEEP_2_RESERVE_S,
                        List.of(new RoutineStep.AimedShot(.1, .1))));
    }

    @Test
    void firstVolleyClampsAtActualArrivalAndStillHandsOverToTheSecond() {
        for (boolean fresh : new boolean[] {false, true}) {
            int[] shots = {0};
            double[] firstMaximum = {Double.NaN};
            var ctx = new AutoRoutines.AutoContext(robot.drive, robot.robotManager, power, () -> false,
                    (min, max) -> frc.lib.catalyst.command.Commands.waitSeconds(max).beforeStarting(() -> {
                        // The second command is constructed before the deferred first command;
                        // count only actual scheduled execution, not callback construction.
                        if (shots[0]++ == 0) {
                            assertEquals(AutoRoutines.FIRST_VOLLEY_MIN_S, min, 1e-9);
                            firstMaximum[0] = max;
                        }
                    }), () -> fresh, () -> true, context().movingAim());
            // Exactly enough for the 1.5 s minimum plus the retained .3 s handoff before the
            // 9.3 s second admission (19.8 s deadline less the 10.5 s reserve).
            Command command = AutoRoutines.toCommand(adaptiveFirstThenSecond(7.5), ctx);
            double elapsed = run(command, 11);
            assertTrue(firstMaximum[0] >= 1.5 && firstMaximum[0] <= 1.7 + 1e-9,
                    "arrival and scheduler handoff consume reserve before the window is supplied: " + firstMaximum[0]);
            assertEquals(2, shots[0], "late first arrival must still admit the complete next callback");
            assertTrue(elapsed < 9.7, "no unused upper-bound wait is inserted: " + elapsed);
            assertStopped(command);
        }
    }

    @Test
    void firstVolleyCanClearEarlyWithoutWaitingItsAvailableMaximum() {
        int[] shots = {0};
        double[] firstMaximum = {Double.NaN};
        var ctx = new AutoRoutines.AutoContext(robot.drive, robot.robotManager, power, () -> false,
                // The ordinary shot callback reports completion once clear, after its min.
                (min, max) -> frc.lib.catalyst.command.Commands.waitSeconds(min).beforeStarting(() -> {
                    if (shots[0]++ == 0) firstMaximum[0] = max;
                }), () -> true, () -> true, context().movingAim());
        Command command = AutoRoutines.toCommand(adaptiveFirstThenSecond(0), ctx);
        double elapsed = run(command, 3);
        assertEquals(4.0, firstMaximum[0], 1e-9);
        assertEquals(2, shots[0]);
        assertTrue(elapsed >= 1.6 && elapsed < 2.1, "cleared first volley does not burn 4.0 s: " + elapsed);
        assertStopped(command);
    }

    @Test
    void lateFirstArrivalUsesRemainingVolleyTimeWithoutLaunchingAnIncompleteSecondPass() {
        for (boolean fresh : new boolean[] {false, true}) {
            int[] shots = {0};
            double[] firstMaximum = {Double.NaN};
            var ctx = new AutoRoutines.AutoContext(robot.drive, robot.robotManager, power, () -> false,
                    (min, max) -> frc.lib.catalyst.command.Commands.waitSeconds(30).beforeStarting(() -> {
                        shots[0]++;
                        firstMaximum[0] = max;
                        assertEquals(AutoRoutines.FIRST_VOLLEY_MIN_S, min, 1e-9);
                    }), () -> fresh, () -> true, context().movingAim());
            // Beyond the feasible 7.5 s boundary; the next cycle cannot fit.
            Command command = AutoRoutines.toCommand(adaptiveFirstThenSecond(9.7), ctx);
            double elapsed = run(command, 21);
            assertEquals(1, shots[0], "no second pass can start once its complete reserve no longer fits");
            assertTrue(firstMaximum[0] > 9 && firstMaximum[0] <= AutoRoutines.remainingAutoSeconds(0, 9.7) + 1e-9,
                    "late arrival uses the actual remaining volley budget, including cleanup: " + firstMaximum[0]);
            assertTrue(elapsed >= AutoRoutines.AUTO_DEADLINE_S && elapsed < 20,
                    "an unfinished volley still stops at the absolute deadline: " + elapsed);
            assertStopped(command);
        }
    }

    @Test
    void finalVolleyReceivesActualRemainingTimeAndStopsAtAbsoluteAutoDeadline() {
        double[] supplied = {Double.NaN, Double.NaN};
        var ctx = new AutoRoutines.AutoContext(robot.drive, robot.robotManager, power, () -> false,
                (min, max) -> {
                    supplied[0] = min;
                    supplied[1] = max;
                    return frc.lib.catalyst.command.Commands.waitSeconds(30);
                }, () -> true, () -> true, context().movingAim());
        Command command = AutoRoutines.toCommand(List.of(new RoutineStep.WaitSeconds(17),
                new RoutineStep.AimedShot(.6, .9, true)), ctx);
        double elapsed = run(command, 21);
        assertEquals(.6, supplied[0], 1e-9);
        assertTrue(supplied[1] > 2.30 && supplied[1] < 2.46,
                "remaining time is evaluated after travel, rather than the old .9 cap: " + supplied[1]);
        assertTrue(elapsed >= 19.8 && elapsed < 20, "absolute deadline still applies: " + elapsed);
        assertStopped(command);
        assertEquals(0, AutoRoutines.remainingAutoSeconds(10, Double.NaN));
        assertEquals(0, AutoRoutines.remainingAutoSeconds(10, 9));
        assertEquals(0, AutoRoutines.remainingAutoSeconds(10, 30));
        assertEquals(19.45, AutoRoutines.remainingAutoSeconds(10, 10), 1e-9);
        assertEquals(.25, AutoRoutines.remainingAutoSeconds(10, 29.2), 1e-9);
        assertEquals(0, AutoRoutines.remainingAutoSeconds(10, 29.46));
    }

    @Test
    void normalFinalVolleyLeavesTimeForCooperativeCleanup() {
        var ctx = new AutoRoutines.AutoContext(robot.drive, robot.robotManager, power, () -> false,
                (min, max) -> frc.lib.catalyst.command.Commands.waitSeconds(max),
                () -> true, () -> true, context().movingAim());
        Command command = AutoRoutines.toCommand(List.of(new RoutineStep.WaitSeconds(17),
                new RoutineStep.AimedShot(.6, .9, true)), ctx);
        double elapsed = run(command, 21);
        assertTrue(elapsed >= 19.45 && elapsed < 19.8, "normal completion has cleanup headroom: " + elapsed);
        assertStopped(command);
    }

    @Test
    void finalVolleyCanEndWhenItsNormalShotReportsClear() {
        var ctx = new AutoRoutines.AutoContext(robot.drive, robot.robotManager, power, () -> false,
                (min, max) -> frc.lib.catalyst.command.Commands.waitSeconds(min),
                () -> true, () -> true, context().movingAim());
        Command command = AutoRoutines.toCommand(List.of(new RoutineStep.AimedShot(.6, .9, true)), ctx);
        double elapsed = run(command, 21);
        assertTrue(elapsed >= .6 && elapsed < .8, "cleared volley need not consume auto clock: " + elapsed);
        assertStopped(command);
    }

    @Test
    void centerAutoWarmsWithoutFeedThenZerosBeforeNormalShotAndCleansUpAtDeadline() {
        robot.drive.resetPose(AutoRoutines.centerStart(false));
        robot.robotManager.setAutoWarmup(() -> true);
        int[] shots = {0};
        var ctx = new AutoRoutines.AutoContext(robot.drive, robot.robotManager, power, () -> false,
                (min, max) -> {
                    assertEquals(19.8, min);
                    assertEquals(19.8, max);
                    return frc.lib.catalyst.command.Commands.waitSeconds(30).beforeStarting(() -> {
                        shots[0]++;
                        assertNativeDriveStopped();
                    });
                }, () -> true, () -> true, context().movingAim());
        Command command = AutoRoutines.centerBackAndShoot(ctx, () -> true);
        run(command, .2);
        assertEquals(0, shots[0]);
        assertFalse(robot.robotManager.getState().isScoring(), "only warmup during retreat");
        assertFalse(robot.hopperManager.isIntaking());
        robot.drive.resetPose(new org.wpilib.math.geometry.Pose2d(3.05,
                AutoRoutines.centerStart(false).getY(), org.wpilib.math.geometry.Rotation2d.fromDegrees(180)));
        run(command, .3);
        assertEquals(1, shots[0], "new accepted fix can stop after minimum retreat");
        double remainder = run(command, 20);
        assertTrue(remainder > 19.1 && remainder < 19.5, "total bound includes retreat " + remainder);
        assertStopped(command);
    }

    @Test
    void centerAutoInterruptionEndsAimIntakeAndDrivetrain() throws InterruptedException {
        Command previousDefault = robot.drive.getDefaultCommand();
        // Native Idle can replace the cleanup's zero before the worker publishes ModuleTargets.
        // An ownership-only default issues no control request, so missing cleanup still fails.
        robot.drive.setDefaultCommand(robot.drive.idleCommand());
        try {
            robot.drive.resetPose(AutoRoutines.centerStart(false));
            var ctx = new AutoRoutines.AutoContext(robot.drive, robot.robotManager, power, () -> false,
                    null, () -> true, () -> true, context().movingAim());
            Command command = AutoRoutines.centerBackAndShoot(ctx, () -> false);
            run(command, .2);
            for (int attempt = 0; attempt < 20 && java.util.Arrays.stream(
                    robot.drivetrain.getState().ModuleTargets)
                    .noneMatch(module -> Math.abs(module.velocity) > .05); attempt++) {
                SimHooks.stepTimingAsync(.005);
                Thread.sleep(5);
            }
            assertTrue(java.util.Arrays.stream(robot.drivetrain.getState().ModuleTargets)
                    .anyMatch(module -> Math.abs(module.velocity) > .05),
                    "retreat must have nonzero native targets before interruption");
            Scheduler.getDefault().cancel(command);
            Scheduler.getDefault().run();
            robot.robotManager.periodic();
            robot.hopperManager.periodic();
            assertStopped(command);
            assertNativeDriveStopped();
        } finally {
            robot.drive.setDefaultCommand(previousDefault);
        }
    }

    private void assertDisruptorTuckedWithoutCollectionOrShot() {
        assertEquals(RobotManagerState.IDLE, robot.robotManager.getState());
        assertEquals(frc.robot.managers.HopperManagerState.IDLE_STOWED, robot.hopperManager.getState());
        assertTrue(robot.hopperManager.operatorWantsStow());
        assertFalse(robot.hopperManager.isIntaking());
        assertEquals(0, aimCalls);
        assertEquals(0, fallbackLimitCalls);
        var intakeRequest = robot.intake.getMechanism().getMotor().getTalonFX().getAppliedControl();
        if (intakeRequest instanceof com.ctre.phoenix6.controls.VoltageOut volts) {
            // The real fixture may still be retracting; only the existing gentle assist is allowed.
            assertEquals(2.75, volts.Output, 1e-9);
        } else {
            assertInstanceOf(com.ctre.phoenix6.controls.NeutralOut.class, intakeRequest);
        }
        var floorRequest = robot.conveyor.getMechanism().getMotor().getTalonFX().getAppliedControl();
        if (floorRequest instanceof com.ctre.phoenix6.controls.VoltageOut volts) {
            assertEquals(2.0, volts.Output, 1e-9, "floor may only assist the bounded retraction");
        } else {
            assertInstanceOf(com.ctre.phoenix6.controls.NeutralOut.class, floorRequest);
        }
        assertInstanceOf(com.ctre.phoenix6.controls.NeutralOut.class,
                robot.feeder.getMechanism().getMotor().getTalonFX().getAppliedControl());
    }

    @Test
    void disruptorRejectsUnfinishedTuckAndClearsPreviousIntakeEjectAndShotIntent() {
        Command previousDefault = robot.drive.getDefaultCommand();
        robot.drive.setDefaultCommand(robot.drive.idleCommand());
        try {
            robot.drive.resetPose(AutoRoutines.Routine.LEFT_DISRUPTOR.startBlue);
            robot.robotManager.startIntake();
            robot.robotManager.requestEject();
            robot.robotManager.prepareScoreRequest();
            frc.lib.catalyst.logging.CatalystLog.log("Numbers/Auto/Path", "");
            var ctx = new AutoRoutines.AutoContext(robot.drive, robot.robotManager, power, () -> false,
                    null, () -> true, () -> false, context().movingAim());
            Command command = AutoRoutines.disruptor(ctx);
            double elapsed = run(command, 4);
            assertTrue(elapsed >= 3 && elapsed < 3.2, "unfinished tuck aborts in its existing bound");
            assertEquals("", org.wpilib.networktables.NetworkTableInstance.getDefault()
                    .getEntry("/Catalyst/Numbers/Auto/Path").getString(""));
            assertDisruptorTuckedWithoutCollectionOrShot();
            assertStopped(command);
            assertEquals(PowerState.IDLE, power.target(), "unfinished tuck must release travel power");
            assertNativeDriveStopped();
        } finally {
            robot.drive.setDefaultCommand(previousDefault);
        }
    }

    @Test
    void disruptorRetainsStowDuringTravelStopsIfTuckIsLostAndCancelsNeutral() {
        Command previousDefault = robot.drive.getDefaultCommand();
        robot.drive.setDefaultCommand(robot.drive.idleCommand());
        try {
            robot.drive.resetPose(AutoRoutines.Routine.LEFT_DISRUPTOR.startBlue);
            boolean[] tucked = {true};
            var ctx = new AutoRoutines.AutoContext(robot.drive, robot.robotManager, power, () -> false,
                    null, () -> true, () -> tucked[0], context().movingAim());
            Command command = AutoRoutines.disruptor(ctx);
            run(command, .2);
            assertEquals("Disruptor bumper curve", org.wpilib.networktables.NetworkTableInstance.getDefault()
                    .getEntry("/Catalyst/Numbers/Auto/Path").getString(""));
            assertTrue(Scheduler.getDefault().isScheduledOrRunning(command));
            assertDisruptorTuckedWithoutCollectionOrShot();
            assertEquals(PowerState.AUTO_FIRST_SEGMENT, power.target());
            for (int i = 0; i < 5; i++) {
                robot.robotManager.startIntake();
                robot.robotManager.requestEject();
                robot.robotManager.prepareScoreRequest();
                run(command, .02);
                assertDisruptorTuckedWithoutCollectionOrShot();
                assertEquals(PowerState.AUTO_FIRST_SEGMENT, power.target(),
                        "re-entering manager IDLE must not remove active traversal power");
            }
            tucked[0] = false;
            run(command, .04);
            assertTrue(Scheduler.getDefault().isScheduledOrRunning(command), "lost tuck holds travel until timeout");
            assertNativeDriveStopped();
            assertDisruptorTuckedWithoutCollectionOrShot();
            Scheduler.getDefault().cancel(command);
            Scheduler.getDefault().run();
            robot.robotManager.periodic();
            robot.hopperManager.periodic();
            assertStopped(command);
            assertDisruptorTuckedWithoutCollectionOrShot();
            assertEquals(PowerState.IDLE, power.target(), "cancellation must release travel power");
            assertNativeDriveStopped();
        } finally {
            robot.drive.setDefaultCommand(previousDefault);
        }
    }

    @Test
    void initialHomeStowAndPowerRequestsReachTheFirstPathWithinTwoLoops() {
        robot.drive.resetPose(AutoRoutines.Routine.LEFT_DEEP.startBlue);
        frc.lib.catalyst.logging.CatalystLog.log("Numbers/Auto/Path", "");
        Command command = AutoRoutines.toCommand(AutoRoutines.trenchBumpSteps(false, false), context());
        run(command, .04);
        assertEquals("Sweep 1 out", org.wpilib.networktables.NetworkTableInstance.getDefault()
                .getEntry("/Catalyst/Numbers/Auto/Path").getString(""),
                "instant setup must not add a separate frame per request before driving");
        assertEquals(PowerState.AUTO_FIRST_SEGMENT, power.requested());
    }

    @Test
    void aLongRoutineStopsBeforeTwentySecondsAndCleansUp() {
        Command command = AutoRoutines.toCommand(List.of(
                new RoutineStep.Request(RobotRequest.START_INTAKE),
                new RoutineStep.Request(RobotRequest.PREPARE_SCORE),
                new RoutineStep.WaitSeconds(30)), context());
        double elapsed = run(command, 20.1);
        assertTrue(elapsed >= 19.8 && elapsed < 20.0, "deadline elapsed " + elapsed);
        assertStopped(command);
    }

    @Test
    void cancellationAlsoEndsAimAndIntake() {
        Command command = AutoRoutines.toCommand(List.of(
                new RoutineStep.Request(RobotRequest.START_INTAKE),
                new RoutineStep.WaitSeconds(30)), context());
        run(command, .2);
        Scheduler.getDefault().cancel(command);
        Scheduler.getDefault().run();
        robot.robotManager.periodic();
        robot.hopperManager.periodic();
        assertStopped(command);
    }

    @Test
    void aPermanentlyClosedTrenchAbortsThePathWithoutStartingTheFollowingShot() {
        robot.drive.resetPose(new org.wpilib.math.geometry.Pose2d(0, 0,
                org.wpilib.math.geometry.Rotation2d.ZERO));
        Command command = AutoRoutines.toCommand(List.of(
                new RoutineStep.DrivePath("Blocked gate", List.of(new PathPoint(0, 0, 0, 1),
                        new PathPoint(0, 0, 0, 1).gated(.12), new PathPoint(2, 0, 0, 1)), 7),
                new RoutineStep.Request(RobotRequest.PREPARE_SCORE),
                new RoutineStep.WaitSeconds(30)), context());
        double elapsed = run(command, 8);
        assertTrue(elapsed >= 7 && elapsed < 7.2, "blocked path elapsed " + elapsed);
        assertStopped(command);
    }

    private Command returnWithPrematureOdometryProgress() {
        robot.robotManager.setAutoWarmup(() -> true);
        robot.robotManager.warmupScoreRequest();
        power.request(PowerState.AUTO_FIRST_SEGMENT);
        // Estimated XY has reached the shooting region, although pitch still says "on the bump".
        robot.drive.resetPose(new org.wpilib.math.geometry.Pose2d(1.1, 0,
                org.wpilib.math.geometry.Rotation2d.ZERO));
        return AutoRoutines.toCommand(List.of(new RoutineStep.DrivePath("Inclined return",
                List.of(new PathPoint(0, 0, 0, 1), new PathPoint(1, 0, 0, .75),
                        new PathPoint(5, 0, 0, .75)), 7, 1, RobotRequest.PREPARE_SCORE, 1)), context());
    }

    @Test
    void inclinedReturnKeepsTravelPowerAndPathHeadingDespitePrematureOdometryProgress() {
        pitchDeg = 8;
        robot.robotManager.periodic();
        Command command = returnWithPrematureOdometryProgress();
        run(command, .2);
        assertEquals(RobotManagerState.WARMUP_SCORE, robot.robotManager.getState());
        assertEquals(PowerState.AUTO_FIRST_SEGMENT, power.requested());
        assertEquals(70.0, power.requested().driveSupplyA());
        assertEquals(0, aimCalls, "inclined path must retain its own heading");
        assertEquals(0, fallbackLimitCalls, "inclined travel is not yet a shooting leg");

        pitchDeg = 0;
        robot.robotManager.periodic();
        run(command, .2);
        assertTrue(robot.robotManager.getState() == RobotManagerState.PREPARE_SCORE
                || robot.robotManager.getState() == RobotManagerState.SCORE);
        assertTrue(power.requested() != PowerState.AUTO_FIRST_SEGMENT);
        assertEquals(40.0, power.requested().driveSupplyA());
        assertTrue(aimCalls > 0, "level path may engage moving aim");
        assertTrue(fallbackLimitCalls > 0, "unavailable aim still uses the translation fallback");
    }

    @Test
    void renewedInclinationCancelsPathShotAndRestoresTravelPowerUntilLevel() {
        Command command = returnWithPrematureOdometryProgress();
        run(command, .2);
        assertTrue(aimCalls > 0);
        int previousAimCalls = aimCalls;
        int previousFallbackCalls = fallbackLimitCalls;

        pitchDeg = -8;
        robot.robotManager.periodic();
        run(command, .2);
        assertEquals(RobotManagerState.WARMUP_SCORE, robot.robotManager.getState());
        assertEquals(PowerState.AUTO_FIRST_SEGMENT, power.requested());
        assertEquals(70.0, power.requested().driveSupplyA());
        assertEquals(previousAimCalls, aimCalls);
        assertEquals(previousFallbackCalls, fallbackLimitCalls);
        assertTrue(aimEnded, "inclination must release moving aim");

        pitchDeg = 0;
        robot.robotManager.periodic();
        run(command, .2);
        assertTrue(aimCalls > previousAimCalls, "level recovery must rearm the path shot");
        assertTrue(power.requested() != PowerState.AUTO_FIRST_SEGMENT);
        assertEquals(40.0, power.requested().driveSupplyA());
    }

    @Test
    void deepReturnStartsPrespinAndTravelWithoutWaitingForRetractionOrBumpFacingYaw() {
        var nt = org.wpilib.networktables.NetworkTableInstance.getDefault()
                .getTable("Catalyst/Numbers/Auto");
        for (boolean right : new boolean[] {false, true}) {
          for (boolean red : new boolean[] {false, true}) {
            for (int leg : new int[] {1, 4}) {
                var back = AutoRoutines.trenchBumpPaths(right, true).get(leg);
                PathPoint entry = back.get(AutoRoutines.bumpEntryGate(back));
                PathPoint actual = red ? AutoRoutines.flipped(entry) : entry;
                var pose = new org.wpilib.math.geometry.Pose2d(actual.x(), actual.y(),
                        org.wpilib.math.geometry.Rotation2d.fromDegrees(actual.headingDeg() + 20));
                var ctx = new AutoRoutines.AutoContext(robot.drive, robot.robotManager, power, () -> red,
                        null, () -> true, () -> false, context().movingAim(), () -> false,
                        () -> pose, () -> true);
                robot.robotManager.cancelStowDeployRequest();
                String label = "Deployed concurrent return " + right + red + leg;
                nt.getEntry("Path").setString("");
                Command command = AutoRoutines.toCommand(List.of(
                        new RoutineStep.Power(PowerState.AUTO_FIRST_SEGMENT),
                        new RoutineStep.Request(RobotRequest.STOP_INTAKE),
                        new RoutineStep.Request(RobotRequest.WARMUP_SCORE),
                        new RoutineStep.Power(PowerState.AUTO_FIRST_SEGMENT),
                        new RoutineStep.DrivePath(label, back, 7, back.size() - 2,
                                RobotRequest.PREPARE_SCORE, back.size() - 2).withDeployedBump()), ctx);
                run(command, .08);
                assertEquals(label, nt.getEntry("Path").getString(""),
                        "return preparation must not consume separate scheduler handovers");
                assertEquals(RobotManagerState.WARMUP_SCORE, robot.robotManager.getState());
                assertFalse(robot.hopperManager.operatorWantsStow());
                assertNotEquals(frc.robot.managers.HopperManagerState.IDLE_STOWED, robot.hopperManager.getState());
                assertEquals(PowerState.AUTO_FIRST_SEGMENT, power.requested());
                assertTrue(robot.shooter.getMechanism().getSetpoint() > 0, "prespin during travel");
                assertFalse(nt.getEntry("HoldingAtGate").getBoolean(true));
                assertFalse(nt.getEntry("IntakeTucked").getBoolean(true));
                assertFalse(nt.getEntry("IntakeBumpReady").getBoolean(true));
                double towardHome = (red ? 1 : -1) * nt.getEntry("RequestedVxMps").getDouble(0);
                assertTrue(towardHome > .05, "drive while yaw corrects, with no clearance wait");
                var feeder = robot.feeder.getMechanism().getMotor().getTalonFX().getAppliedControl();
                if (feeder instanceof com.ctre.phoenix6.controls.VoltageOut volts) {
                    assertTrue(volts.Output <= 0, "no forward feed before physical clearance and readiness");
                } else {
                    assertInstanceOf(com.ctre.phoenix6.controls.NeutralOut.class, feeder);
                }
                Scheduler.getDefault().cancel(command);
                Scheduler.getDefault().run();
                robot.robotManager.periodic();
                robot.hopperManager.periodic();
            }
          }
        }
    }

    @Test
    void firstCollectionMarkerStartsIntakeWithoutPrespinningTheShooter() throws Exception {
        for (boolean red : new boolean[] {false, true}) {
            // First-pass prespin moved to the return handoff (11973e5); this marker only collects.
            var out = AutoRoutines.undercutPaths(false).get(0);
            int markerIndex = AutoRoutines.trenchBumpIntakeOutAt()[0];
            PathPoint marker = out.get(markerIndex);
            PathPoint actual = red ? AutoRoutines.flipped(marker) : marker;
            PathPoint next = red ? AutoRoutines.flipped(out.get(markerIndex + 1)) : out.get(markerIndex + 1);
            // Native pose publishes asynchronously. Start 5 cm beyond the real safe marker,
            // not on its strict progress boundary, and fence the reset before running commands.
            robot.drive.driveFieldAbsolute(0, 0, 0);
            assertNativeDriveStopped();
            double dx = next.x() - actual.x(), dy = next.y() - actual.y();
            double length = Math.hypot(dx, dy);
            assertTrue(length > .05);
            var resetPose = new org.wpilib.math.geometry.Pose2d(actual.x() + .05 * dx / length,
                    actual.y() + .05 * dy / length,
                    org.wpilib.math.geometry.Rotation2d.fromDegrees(actual.headingDeg()));
            robot.drive.resetPose(resetPose);
            for (int attempt = 0; attempt < 20; attempt++) {
                var observed = robot.drive.getPose();
                if (observed.getTranslation().getDistance(resetPose.getTranslation()) <= .01
                        && Math.abs(observed.getRotation().minus(resetPose.getRotation()).getDegrees()) <= 1) break;
                SimHooks.stepTimingAsync(.005);
                Thread.sleep(5);
            }
            assertTrue(robot.drive.getPose().getTranslation().getDistance(resetPose.getTranslation()) <= .01,
                    "native pose must reflect the reset before testing the real collection marker");
            assertEquals(0, robot.drive.getPose().getRotation().minus(resetPose.getRotation()).getDegrees(), 1);
            var ctx = new AutoRoutines.AutoContext(robot.drive, robot.robotManager, power, () -> red,
                    null, () -> true, () -> true, context().movingAim(), () -> true);
            Command command = AutoRoutines.toCommand(List.of(
                    new RoutineStep.Power(PowerState.AUTO_FIRST_SEGMENT),
                    new RoutineStep.DrivePath("Deep collection prespin", out, 7,
                            AutoRoutines.trenchBumpIntakeOutAt()[0], RobotRequest.START_INTAKE)), ctx);
            run(command, .24);
            var autoNt = org.wpilib.networktables.NetworkTableInstance.getDefault().getTable("Catalyst/Numbers/Auto");
            assertNotEquals(RobotManagerState.WARMUP_SCORE, robot.robotManager.getState(),
                    () -> "red=" + red + " pose=" + robot.drive.getPose()
                            + " progress=" + autoNt.getEntry("ProgressM").getDouble(-1)
                            + " bump=" + autoNt.getEntry("BumpStatus").getString("")
                            + " lost=" + autoNt.getEntry("Lost").getString(""));
            assertEquals(frc.robot.managers.HopperManagerState.INTAKING, robot.hopperManager.getState());
            assertFalse(robot.hopperManager.operatorWantsStow());
            assertEquals(PowerState.AUTO_FIRST_SEGMENT, power.requested(), "retain intake and drive allowances");
            assertTrue(assertInstanceOf(com.ctre.phoenix6.controls.VoltageOut.class,
                    robot.intake.getMechanism().getMotor().getTalonFX().getAppliedControl()).Output > 0);
            var feederRequest = robot.feeder.getMechanism().getMotor().getTalonFX().getAppliedControl();
            if (feederRequest instanceof com.ctre.phoenix6.controls.VoltageOut volts) {
                assertEquals(-1.5, volts.Output, 1e-9, "prespin retains reverse intake, never forward staging");
            } else {
                assertInstanceOf(com.ctre.phoenix6.controls.NeutralOut.class, feederRequest);
            }
            Scheduler.getDefault().cancel(command);
            Scheduler.getDefault().run();
            robot.robotManager.periodic();
            robot.hopperManager.periodic();
        }
    }
}
