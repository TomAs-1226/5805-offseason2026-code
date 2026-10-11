package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.autos.AutoRoutines;
import org.junit.jupiter.api.Test;
import org.wpilib.opmode.Autonomous;

class NumbersAutosTest {
    @Test void centerChooserStartAndDriverStationNameAgreeOnBothAlliances() {
        var registration = Robot.CenterBackAndShoot.class.getAnnotation(Autonomous.class);
        assertNotNull(registration);
        assertEquals(NumbersAutos.CENTER_AUTO_NAME, registration.name());
        for (boolean red : new boolean[] {false, true}) {
            var ctx = new AutoRoutines.AutoContext(null, null, null, () -> red, null);
            var autos = new NumbersAutos(null, ctx);
            assertEquals(AutoRoutines.centerStart(red),
                    autos.startPoseFor(NumbersAutos.CENTER_AUTO_NAME).orElseThrow());
            assertTrue(autos.startsBlind(NumbersAutos.CENTER_AUTO_NAME),
                    "placed start must replace a leftover pose when there is no new camera fix");
            assertTrue(autos.startPoseFor("Leave").isEmpty());
            assertFalse(autos.startsBlind("Leave"));
            assertEquals("Do nothing", autos.selector().getSelectedName());
        }
    }
}
