package frc.robot.autos;

import frc.robot.managers.RobotManager;

/**
 * The {@link RobotManager} public requests a routine step can issue.
 *
 * <p>Every case here is a direct call to an existing {@code RobotManager} method - see that class's
 * own javadoc for what each one actually does. Nothing new was added to {@code RobotManager} to
 * support autos; where team 581's auto asked its {@code RobotManager} (or a manager beneath it) for
 * something Numbers' {@code RobotManager} does not expose, the step is left out of the routine rather
 * than invented here. {@link AutoRoutines} lists what was skipped.
 */
public enum RobotRequest {
    /** {@link RobotManager#homeDeployRequest()} - 581's {@code homeDeployInAutoRequest()}. */
    HOME_DEPLOY,

    /** {@link RobotManager#homeShooterHoodRequest()}. */
    HOME_HOOD,

    /** {@link RobotManager#startIntake()} - 581's {@code intakeAutoRequest()}. */
    START_INTAKE,

    /** {@link RobotManager#stopIntake()} - 581's {@code cancelIntakeRequest()}. The intake stays out. */
    STOP_INTAKE,

    /**
     * {@link RobotManager#stowDeployRequest()} - pull the intake in, as the driver's retract button
     * does. It stays in until the next {@link #START_INTAKE}. Nothing shoots while it is in.
     */
    STOW_INTAKE,

    /**
     * {@link RobotManager#warmupScoreRequest()} - spins the shooter with the hood down while still
     * driving in. Stands in for 581's {@code shooter.prepareScoreRequest(warmupDistance)}, which took
     * an explicit distance; Numbers' {@code RobotManager} has no such overload; live distance is the
     * aiming task's job (see {@code RobotManager#setScoringDistanceMeters}).
     */
    WARMUP_SCORE,

    /** {@link RobotManager#prepareScoreRequest()} - 581's {@code prepareScoreRequest()}. */
    PREPARE_SCORE,

    /** {@link RobotManager#idleRequest()}. */
    IDLE,
}
