package frc.robot.aiming;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;

import org.junit.jupiter.api.Test;

class AimedDriveTest {

    @Test
    void aBlueDriversSticksAreTheFieldsAndARedDriversAreTurnedHalfATurn() {
        // Pushing forward from the Blue wall drives toward +x; from the Red wall, toward -x.
        assertArrayEquals(new double[] {1.5, 0.5}, AimedDrive.toField(1.5, 0.5, false), 0.0);
        assertArrayEquals(new double[] {-1.5, -0.5}, AimedDrive.toField(1.5, 0.5, true), 0.0);
    }
}
