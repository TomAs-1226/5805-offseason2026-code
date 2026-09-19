package frc.robot.drive;

/**
 * Overdrive: while it is held, Numbers drives at the drivetrain's full speed and the mechanisms give up battery
 * current so the wheels can have it - team 581's turbo for this robot, plus the speed.
 *
 * <p>The current is the power manager's {@link frc.robot.power.PowerState#TURBO TURBO} state: 70 A for each drive
 * motor instead of 40, and the shooter, intake, deploy, hood, feeder and conveyor cut to 581's turbo figures. The
 * speed is the driver's cap, lifted from 581's normal {@value #NORMAL_SPEED_MPS} m/s (Swerve.MAX_LINEAR_RATE) to the
 * drivetrain's top speed; with 581's 7.67:1 gearing the top speed is 4.02 m/s, under that cap, and the current is
 * all overdrive adds.
 *
 * <p>It engages only in teleop, never while the robot is shooting (a shot's own speed cap rules then, and turbo would
 * starve the feeder) and never while the brownout monitor predicts a brownout; it drops out the moment any of those
 * stops holding, and a held button does not re-engage it until it has been let go and pressed again after a brownout
 * warning. Catalyst Console reads {@code /Catalyst/Drive/Overdrive} and {@code SpeedCapMps} and shows it the way the
 * Model S Plaid does.
 *
 * <p>Pure: one {@link #update} a loop with what the robot knows; the caller applies {@link #speedCapMps} and hands
 * {@link #engaged} to {@code PowerManager.setTurbo}.
 */
public final class Overdrive {

    /** 581's normal speed cap, m/s (Swerve.MAX_LINEAR_RATE). */
    public static final double NORMAL_SPEED_MPS = 4.75;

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
