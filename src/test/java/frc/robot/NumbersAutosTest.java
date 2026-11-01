package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.autos.AutoRoutines;
import org.junit.jupiter.api.Test;
import org.wpilib.opmode.Autonomous;

class NumbersAutosTest {
    @Test void everyPlacedAutoHasTheSameCorrectHeadingThroughDriverStationAndConsoleOnBothAlliances()
            throws Exception {
        var blueStarts = new java.util.LinkedHashMap<String, org.wpilib.math.geometry.Pose2d>();
        for (var routine : NumbersAutos.PLACED_ROUTINES) {
            boolean right = routine.label.startsWith("Right");
            // The trench preload starts alliance side of the trench, square, shooter toward the field.
            // The bump start is the same, against the bump in its lane.
            boolean bump = routine.label.contains("bump start");
            // The trench dip starts where the trench preload does.
            boolean preload = routine.label.contains("preload") || bump || routine.label.contains("trench dip");
            double laneY = bump ? 5.46 : preload ? 7.42 : 7.45;
            blueStarts.put(routine.label, new org.wpilib.math.geometry.Pose2d(preload ? 3.527 : 4.43,
                    right ? frc.robot.field.RebuiltField.FIELD_WIDTH_Y - laneY : laneY,
                    // The trench dip is set down at the preload's mark the other way round, shooter to the guardrail.
                    org.wpilib.math.geometry.Rotation2d.fromDegrees((right ? 90 : -90)
                            * (preload && !routine.label.contains("trench dip") ? -1 : 1))));
        }
        blueStarts.put(NumbersAutos.CENTER_AUTO_NAME, new org.wpilib.math.geometry.Pose2d(3.55,
                frc.robot.field.RebuiltField.BLUE_HUB_CENTER.getY(),
                org.wpilib.math.geometry.Rotation2d.fromDegrees(180)));
        assertEquals(14, blueStarts.size());
        org.wpilib.tunable.TunableRegistry.reset();
        try (var nt = org.wpilib.networktables.NetworkTableInstance.create()) {
            nt.startLocal();
            org.wpilib.tunable.TunableRegistry.registerBackend("",
                    new org.wpilib.backend.NetworkTablesTunableBackend(nt, "/Tunables"));
            var red = new java.util.concurrent.atomic.AtomicBoolean(false);
            var autos = new NumbersAutos(null,
                    new AutoRoutines.AutoContext(null, null, null, red::get, null));
            try (var bridge = new AutoChooserBridge(nt, "Auto Selector", autos.selector());
                 var picker = nt.getTable("Auto Selector").getStringTopic("selected").publish()) {
                org.wpilib.tunable.TunableRegistry.update();
                // The same chooser survives the alliance change: no cached Blue start is allowed.
                for (boolean alliance : new boolean[] {false, true}) {
                    red.set(alliance);
                    for (var entry : blueStarts.entrySet()) {
                        picker.set(entry.getKey());
                        for (int i = 0; i < 25; i++) {
                            bridge.update();
                            org.wpilib.tunable.TunableRegistry.update();
                            if (entry.getKey().equals(autos.selector().getSelectedName())) break;
                            Thread.sleep(10);
                        }
                        assertEquals(entry.getKey(), autos.selector().getSelectedName());
                        var blue = entry.getValue();
                        var expected = alliance ? new org.wpilib.math.geometry.Pose2d(
                                frc.robot.field.RebuiltField.FIELD_LENGTH_X - blue.getX(),
                                frc.robot.field.RebuiltField.FIELD_WIDTH_Y - blue.getY(),
                                blue.getRotation().plus(org.wpilib.math.geometry.Rotation2d.fromDegrees(180))) : blue;
                        for (String selection : java.util.List.of(entry.getKey(), NumbersAutos.CHOOSER_OP_MODE)) {
                            var actual = autos.startPoseFor(selection).orElseThrow();
                            String context = entry.getKey() + " red=" + alliance + " via=" + selection;
                            assertEquals(expected.getX(), actual.getX(), 1e-9, context);
                            assertEquals(expected.getY(), actual.getY(), 1e-9, context);
                            assertEquals(0, expected.getRotation().minus(actual.getRotation()).getRadians(), 1e-9, context);
                        }
                    }
                }
                for (String inert : java.util.List.of("Do nothing", "Do Nothing")) {
                    assertTrue(autos.startPoseFor(inert).isEmpty(), "an inert fallback must not reset field heading");
                    assertFalse(autos.startsBlind(inert));
                }
            }
        } finally {
            org.wpilib.tunable.TunableRegistry.reset();
        }
    }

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
                        "Left trench preload 1-pass", "Right trench preload 1-pass",
                        "Right bump start 1-pass",
                        "Left Dolphin buddy 2-sweep", "Right Dolphin buddy 2-sweep",
                        "Left trench dip 1-pass", "Right trench dip 1-pass",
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
