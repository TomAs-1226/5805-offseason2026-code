package frc.robot.power;

/**
 * How much supply current each of Numbers' mechanisms may draw, by what the robot is doing: team 581's
 * {@code PowerManagerState} for this robot (team581/offseason-2026, comp-bot, power_manager, 2026-09-18), amps per
 * motor.
 *
 * <p>The drive column is 581's table as written, but it is not what 581's comp bot drives with. Its
 * {@code Swerve.applyCurrentLimits} writes {@code IS_COMP_BOT ? comp.CurrentLimits : practice.CurrentLimits
 * .withSupplyCurrentLimit(amps)}, and the conditional binds the new limit to the practice bot's side alone: the comp
 * bot keeps its initial {@value #DRIVE_SUPPLY_A} A in every state. Numbers does the same ({@link #driveSupplyA()}),
 * except in {@link #TURBO} and auto collection travel. Thomas requested more auto drive torque after
 * the October 9 practice; AUTO_FIRST_SEGMENT used 70 A, returning to 40 A for shots. The 2026-10-30
 * match log sagged from 12.9 V to 6.9 V within 3 s of auto, shoving the robot off its bump lane, and
 * browned out the radio in teleop; Thomas set 60 A on 2026-10-30 while the power path is checked.
 */
public enum PowerState {
    //                   shooter intake deploy hood feeder conveyor drive
    AUTO_FIRST_SEGMENT(50, 80, 15, 40, 10, 10, 60),
    PRIORITIZE_INTAKE(50, 85, 15, 40, 10, 10, 10),
    IDLE(50, 50, 25, 40, 10, 10, 35),
    SCORING(50, 20, 15, 40, 22, 20, 30),
    SCORING_FAR(50, 20, 15, 40, 16.5, 15, 20),
    BEAST_MODE(50, 10, 15, 40, 33, 30, 20),
    // Shooting transport gets 10% more supply allowance; its 12 V and stator limits remain.
    // Match scoring's shooter allowance for the higher-RPM shuttle; retain conveyor cadence
    // limits and existing 80 A peak torque / 150 A stator protections in ShooterConfig.
    FEEDING(50, 20, 15, 40, 33, 30, 35),
    FEEDING_FAR(50, 20, 15, 40, 16.5, 15, 30),
    TURBO(30, 5, 18, 10, 10, 10, 70);

    /**
     * The drive's supply limit outside turbo, A per motor: 581's comp bot's ({@code CompTunerConstants}
     * driveInitialConfigs), which Numbers' TunerConstants keeps.
     */
    public static final double DRIVE_SUPPLY_A = 40.0;

    public final double shooterA;
    public final double intakeA;
    public final double deployA;
    public final double hoodA;
    public final double feederA;
    public final double conveyorA;
    /** 581's table value for the drive; see {@link #driveSupplyA()} for what Numbers applies. */
    public final double tableDriveA;

    PowerState(double shooterA, double intakeA, double deployA, double hoodA, double feederA, double conveyorA,
            double tableDriveA) {
        this.shooterA = shooterA;
        this.intakeA = intakeA;
        this.deployA = deployA;
        this.hoodA = hoodA;
        this.feederA = feederA;
        this.conveyorA = conveyorA;
        this.tableDriveA = tableDriveA;
    }

    /** The drive's supply limit in this state, A per motor: {@value #DRIVE_SUPPLY_A}, or the table's in turbo/auto travel. */
    public double driveSupplyA() {
        return this == TURBO || this == AUTO_FIRST_SEGMENT ? tableDriveA : DRIVE_SUPPLY_A;
    }

    /** The seven limits in {@link PowerManager.Load} order, A. */
    double[] limits() {
        return new double[] {shooterA, intakeA, deployA, hoodA, feederA, conveyorA, driveSupplyA()};
    }
}
