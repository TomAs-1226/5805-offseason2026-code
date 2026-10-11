package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.autos.AutoRoutines;
import org.junit.jupiter.api.Test;
import org.wpilib.opmode.Autonomous;

class NumbersAutosTest {
    @Test void fallbackAutosHaveMatchingDriverStationNamesAndPlacedStartsOnBothAlliances() {
        var routines = java.util.List.of(
                AutoRoutines.Routine.LEFT_DEEP_ONE_PASS,
                AutoRoutines.Routine.RIGHT_DEEP_ONE_PASS,
                AutoRoutines.Routine.LEFT_DISRUPTOR,
                AutoRoutines.Routine.RIGHT_DISRUPTOR);
        var modes = java.util.List.of(Robot.LeftDeepOnePass.class,
                Robot.RightDeepOnePass.class, Robot.LeftTrenchDisruptor.class,
                Robot.RightTrenchDisruptor.class);
        var names = new java.util.HashSet<String>();
        for (int i = 0; i < routines.size(); i++) {
            var routine = routines.get(i);
            var registration = modes.get(i).getAnnotation(Autonomous.class);
            assertNotNull(registration);
            assertEquals(routine.label, registration.name());
            assertTrue(names.add(registration.name()), "new names must be distinct");
            assertTrue(registration.name().length() <= 32);
            assertTrue(registration.description().length() <= 64);
            assertTrue(NumbersAutos.PLACED_ROUTINES.contains(routine), "must be in the Console chooser");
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


    @Test void advertisedChoicesContainOnlyDeepSweepsAndCurrentFallbacks() throws Exception {
        org.wpilib.tunable.TunableRegistry.reset();
        try (var nt = org.wpilib.networktables.NetworkTableInstance.create()) {
            nt.startLocal();
            org.wpilib.tunable.TunableRegistry.registerBackend("",
                    new org.wpilib.backend.NetworkTablesTunableBackend(nt, "/Tunables"));
            var ctx = new AutoRoutines.AutoContext(null, null, null, () -> false, null);
            var autos = new NumbersAutos(null, ctx);
            try (var bridge = new AutoChooserBridge(nt, "Auto Selector", autos.selector())) {
                org.wpilib.tunable.TunableRegistry.update();
                bridge.update();
                var expected = java.util.Set.of("Do Nothing", "Do nothing",
                        "Center back-and-shoot", "Left deep 2-sweep", "Right deep 2-sweep",
                        "Left deep 1-pass", "Right deep 1-pass",
                        "Left trench disruptor", "Right trench disruptor");
                assertEquals(expected, java.util.Set.of(nt.getTable("Auto Selector").getEntry("options")
                        .getStringArray(new String[0])), "Console must advertise only current selectable routes");
                var ds = new java.util.HashSet<String>();
                for (Class<?> mode : Robot.class.getDeclaredClasses()) {
                    var annotation = mode.getAnnotation(Autonomous.class);
                    if (annotation != null) ds.add(annotation.name());
                }
                var expectedDs = new java.util.HashSet<>(expected);
                expectedDs.remove("Do Nothing"); // library's built-in inert fallback alias
                expectedDs.add("Selected on dashboard");
                assertEquals(expectedDs, ds, "DS and Console must expose the same current routes");
                assertTrue(AutoRoutines.Routine.values().length > NumbersAutos.PLACED_ROUTINES.size(),
                        "historical 581 factories remain internal, never offered");
            }
        } finally {
            org.wpilib.tunable.TunableRegistry.reset();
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
            assertTrue(autos.startPoseFor("Shoot and leave").isEmpty());
            assertFalse(autos.startsBlind("Shoot and leave"));
            assertEquals("Do nothing", autos.selector().getSelectedName());
        }
    }
}
