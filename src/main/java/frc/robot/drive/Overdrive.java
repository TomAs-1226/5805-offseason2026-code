package frc.robot.drive;

/**
 * Overdrive: while the driver holds it, Numbers drives at the drivetrain's full speed and the mechanisms give up
 * battery current so the wheels can have it - team 581's TURBO_MODE for this robot, plus the speed.
 *
 * <p>581's power manager, in turbo, drops the intake to {@value #INTAKE_SUPPLY_A} A, the hood to
 * {@value #HOOD_SUPPLY_A} A and the shooter to {@value #SHOOTER_SUPPLY_A} A of supply current (their PowerManagerState
 * table; Numbers' Intake, Hood and ShooterConfig keep the same figures in their comments). Overdrive does that, and
 * lifts the driver's speed cap from 581's normal {@value #NORMAL_SPEED_MPS} m/s (Swerve.MAX_LINEAR_RATE) to the
 * drivetrain's top speed. Nothing else changes: the drive's own current limits stay what the slip current allows.
 *
 * <p>It engages only in teleop, never while the robot is shooting (a shot's own speed cap rules then) and never while
 * the brownout monitor predicts a brownout; it drops out the moment any of those stops holding, and a held button
 * does not re-engage it until it has been let go and pressed again after a brownout warning. Catalyst Console reads
 * {@code /Catalyst/Drive/Overdrive} and {@code SpeedCapMps} and shows it the way the Model S Plaid does.
 *
 * <p>Pure: one {@link #update} a loop with what the robot knows; the caller applies {@link #speedCapMps} and, on a
 * change of {@link #engaged}, the current limits.
 */
public final class Overdrive {

    /** 581's normal speed cap, m/s (Swerve.MAX_LINEAR_RATE). */
    public static final double NORMAL_SPEED_MPS = 4.75;
    /** 581's turbo supply limits, A. */
    public static final double INTAKE_SUPPLY_A = 5.0;
    public static final double HOOD_SUPPLY_A = 10.0;
    public static final double SHOOTER_SUPPLY_A = 30.0;

    private final double topSpeedMps;
    private boolean engaged;
    private boolean lockedOut;

    /** @param topSpeedMps the drivetrain's top speed (Phoenix's kSpeedAt12Volts), m/s */
    public Overdrive(double topSpeedMps) {
        this.topSpeedMps = Double.isFinite(topSpeedMps) && topSpeedMps > 0 ? topSpeedMps : NORMAL_SPEED_MPS;
    }

    /**
     * One loop.
     *
     * @param held          the driver is holding the overdrive button
     * @param teleop        enabled in teleop
     * @param shooting      the robot is scoring or feeding
     * @param brownoutRisk  the brownout monitor predicts a brownout
     * @return whether overdrive is engaged after this loop
     */
    public boolean update(boolean held, boolean teleop, boolean shooting, boolean brownoutRisk) {
        if (!held) {
            lockedOut = false;
        }
        if (brownoutRisk && held) {
            // The battery could not carry it: out now, and not back until the button has been let go.
            lockedOut = true;
        }
        engaged = held && teleop && !shooting && !brownoutRisk && !lockedOut;
        return engaged;
    }

    public boolean engaged() {
        return engaged;
    }

    /** The driver's speed cap now, m/s: the top speed in overdrive, 581's normal cap otherwise. */
    public double speedCapMps() {
        return engaged ? topSpeedMps : Math.min(NORMAL_SPEED_MPS, topSpeedMps);
    }
}
