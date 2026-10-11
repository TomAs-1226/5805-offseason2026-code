package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.autos.AutoRoutines;
import org.junit.jupiter.api.Test;
import org.wpilib.opmode.Autonomous;

class NumbersAutosTest {
    @Test void fallbackAutosHaveMatchingDriverStationNamesAndPlacedStartsOnBothAlliances() {
        var routines = java.util.List.of(
                AutoRoutines.Routine.LEFT_SHALLOW_ONE_PASS, AutoRoutines.Routine.LEFT_DEEP_ONE_PASS,
                AutoRoutines.Routine.RIGHT_SHALLOW_ONE_PASS, AutoRoutines.Routine.RIGHT_DEEP_ONE_PASS,
                AutoRoutines.Routine.DISRUPTOR);
        var modes = java.util.List.of(Robot.LeftShallowOnePass.class, Robot.LeftDeepOnePass.class,
                Robot.RightShallowOnePass.class, Robot.RightDeepOnePass.class, Robot.MiddleDisruptor.class);
        var names = new java.util.HashSet<String>();
        for (int i = 0; i < routines.size(); i++) {
            var routine = routines.get(i);
            var registration = modes.get(i).getAnnotation(Autonomous.class);
            assertNotNull(registration);
            assertEquals(routine.label, registration.name());
            assertTrue(names.add(registration.name()), "new names must be distinct");
            assertTrue(registration.name().length() <= 32);
            assertTrue(registration.description().length() <= 64);
            assertTrue(NumbersAutos.FROM_581.contains(routine), "must be in the Console chooser");
            for (boolean red : new boolean[] {false, true}) {
                var ctx = new AutoRoutines.AutoContext(null, null, null, () -> red, null);
                var autos = new NumbersAutos(null, ctx);
                var expected = red ? frc.lib.catalyst.util.AllianceFlipUtil.flip(routine.startBlue)
                        : routine.startBlue;
                assertEquals(expected, autos.startPoseFor(registration.name()).orElseThrow());
                assertTrue(autos.startsBlind(registration.name()), "never reuse a pose from before placement");
                assertEquals("Do nothing", autos.selector().getSelectedName());
            }
        }
        for (var routine : AutoRoutines.Routine.values()) {
            if (!routines.contains(routine)) assertFalse(names.contains(routine.label));
        }
    }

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
