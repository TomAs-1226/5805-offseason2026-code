package frc.robot.aiming;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import com.ctre.phoenix6.swerve.SwerveModule;

import org.junit.jupiter.api.Test;

class AimedDriveTest {

    @Test
    void nativeFacingRequestsUseTheScaledShotCapAndRestoreItOnDriverRelease() {
        for (ShotAim.Mode mode : ShotAim.Mode.values()) {
            var aim = new ShotAim(new AimDriveShaper(new AimDriveShaper.Config(), new double[0][]));
            var drive = new AimedDrive(SwerveModule.DriveRequestType.Velocity);
            aim.start(mode, 0);
            for (int i = 0; i < 60; i++) {
                aim.updateMeasuredMotion(i * .02, 13, 4, 0, 0, -5, 0, 0, 0, 10, 4);
            }
            double base = mode == ShotAim.Mode.SCORE ? .75 : 4;
            assertEquals(-base, drive.request(aim).VelocityX, 1e-12);
            aim.setDriverSpeedScale(.7);
            assertEquals(-base * .7, drive.request(aim).VelocityX, 1e-12,
                    "a cached request cannot bypass a newly lowered driver cap");
            aim.updateMeasuredMotion(1.2, 13, 4, 0, 0, -3.5, 0, 0, 0, 10, 4);
            var slowed = drive.request(aim);
            assertEquals(-base * .7, slowed.VelocityX, 1e-12);
            assertEquals(0, slowed.VelocityY, 1e-12);
            assertEquals(SwerveModule.DriveRequestType.Velocity, slowed.DriveRequestType);
            aim.setDriverSpeedScale(1);
            aim.updateMeasuredMotion(1.22, 13, 4, 0, 0, -5, 0, 0, 0, 10, 4);
            assertEquals(-base, drive.request(aim).VelocityX, 1e-12);
            assertEquals(base, aim.capMps(), 1e-12);
        }
    }

    @Test void defaultConstructorRetainsTheExistingAutonomousRequestMode() {
        var aim = new ShotAim(new AimDriveShaper(new AimDriveShaper.Config(), new double[0][]));
        aim.start(ShotAim.Mode.SCORE, 0);
        aim.update(0, 13, 4, 0, 0, 0, 0, 10, 4);
        assertEquals(SwerveModule.DriveRequestType.OpenLoopVoltage, new AimedDrive().request(aim).DriveRequestType);
        aim.stop();
        assertNull(new AimedDrive().request(aim));
    }

    @Test
    void aBlueDriversSticksAreTheFieldsAndARedDriversAreTurnedHalfATurn() {
        // Pushing forward from the Blue wall drives toward +x; from the Red wall, toward -x.
        assertArrayEquals(new double[] {1.5, 0.5}, AimedDrive.toField(1.5, 0.5, false), 0.0);
        assertArrayEquals(new double[] {-1.5, -0.5}, AimedDrive.toField(1.5, 0.5, true), 0.0);
    }
}
