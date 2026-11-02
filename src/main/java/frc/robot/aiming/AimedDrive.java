package frc.robot.aiming;

import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;
import org.wpilib.math.geometry.Rotation2d;
import java.util.function.BooleanSupplier;

/**
 * Drives Numbers' swerve while it aims: {@link ShotAim}'s velocity, heading and feedforward handed to Phoenix's facing
 * request - the X1's turret mode for this robot, and what 581's Swerve does in its SCORE and FEED states.
 *
 * <p>Both the velocity and the target direction are field-absolute (Blue Alliance perspective): ShotAim works on the
 * field, so nothing is turned for the operator here, and a Red-side driver's sticks are turned into the field's frame
 * by {@link #toField} before they reach ShotAim. Phoenix adds the feedforward to its heading loop and clamps the sum
 * to the rate limit (its facing request does, read from the 26.50 bytecode); ShotAim already caps the feedforward.
 */
public final class AimedDrive {

    private final SwerveRequest.FieldCentricFacingAngle facing;
    private final BooleanSupplier closedLoopVelocity;
    private double kP = Double.NaN;

    /**
     * @param driveRequestType how the drive motors follow the velocity: open-loop voltage (as the X1 and Phoenix's
     *                         default do) until the drive gains are tuned, then closed-loop velocity
     */
    public AimedDrive(SwerveModule.DriveRequestType driveRequestType) {
        this(() -> driveRequestType == SwerveModule.DriveRequestType.Velocity);
    }

    /** The same live teleop mode as ordinary driving; autonomous may keep open-loop requests. */
    public AimedDrive(BooleanSupplier closedLoopVelocity) {
        this.closedLoopVelocity = closedLoopVelocity;
        facing = new SwerveRequest.FieldCentricFacingAngle()
                .withDriveRequestType(SwerveModule.DriveRequestType.OpenLoopVoltage)
                .withForwardPerspective(SwerveRequest.ForwardPerspectiveValue.BlueAlliance)
                .withTargetDirectionPerspective(SwerveRequest.TargetDirectionPerspectiveValue.BlueAlliance);
        // Headings wrap: 179 degrees and -179 are two apart, not 358.
        facing.HeadingController.enableContinuousInput(-Math.PI, Math.PI);
    }

    public AimedDrive() {
        this(SwerveModule.DriveRequestType.OpenLoopVoltage);
    }

    /**
     * One loop: send ShotAim's answer to the drivetrain. Returns false, sending nothing, when ShotAim has no usable aim
     * this loop - the caller then drives as it would without aiming, so the driver is never left without the robot.
     */
    public boolean apply(SwerveDrivetrain<?, ?, ?> drivetrain, ShotAim aim) {
        SwerveRequest.FieldCentricFacingAngle request = request(aim);
        if (request == null) return false;
        drivetrain.setControl(request);
        return true;
    }

    /** Package-visible to verify the native request and both absolute perspectives. */
    SwerveRequest.FieldCentricFacingAngle request(ShotAim aim) {
        double[] v = aim.velocity();
        double direction = aim.robotDirectionRad();
        double feedforward = aim.feedforwardRadps();
        if (!aim.active() || !(Double.isFinite(v[0]) && Double.isFinite(v[1]) && Double.isFinite(direction)
                && Double.isFinite(feedforward))) {
            return null;
        }
        HeadingTracker.Config c = aim.tracker().config();
        if (c.kP() != kP) {
            kP = c.kP();
            facing.HeadingController.setP(kP);
        }
        return facing.withDriveRequestType(closedLoopVelocity.getAsBoolean()
                ? SwerveModule.DriveRequestType.Velocity : SwerveModule.DriveRequestType.OpenLoopVoltage)
                .withVelocityX(v[0]).withVelocityY(v[1])
                .withTargetDirection(Rotation2d.fromRadians(direction))
                .withTargetRateFeedforward(feedforward)
                .withMaxAbsRotationalRate(c.maxRateRadps());
    }

    /**
     * The driver's velocity - forward and left as they stand behind their alliance wall - on the field's frame: the
     * same on Blue, turned half a turn on Red, where the driver faces the other way down the field.
     */
    public static double[] toField(double forwardMps, double leftMps, boolean red) {
        return red ? new double[] {-forwardMps, -leftMps} : new double[] {forwardMps, leftMps};
    }
}
