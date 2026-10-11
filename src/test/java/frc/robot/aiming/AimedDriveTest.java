package frc.robot.aiming;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import com.ctre.phoenix6.swerve.SwerveModule;

import org.junit.jupiter.api.Test;

class AimedDriveTest {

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
