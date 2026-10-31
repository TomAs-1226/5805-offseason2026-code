package frc.robot.power;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.power.PowerManager.Channel;
import frc.robot.power.PowerManager.Load;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;
import java.util.Queue;
import org.junit.jupiter.api.Test;

class PowerManagerTest {

    /** Every write, in order, as "LOAD=amps". */
    private final List<String> writes = new ArrayList<>();

    private Map<Load, Channel> recordingChannels() {
        Map<Load, Channel> channels = new EnumMap<>(Load.class);
        for (Load load : Load.values()) {
            channels.put(load, amps -> writes.add(load + "=" + (int) amps));
        }
        return channels;
    }

    @Test
    void autoTravelAndTurboGetSeventyAmpsWhileScoringKeepsForty() {
        assertEquals(50, PowerState.IDLE.intakeA, 0.0);
        assertEquals(22, PowerState.SCORING.feederA, 0.0);
        assertEquals(30, PowerState.BEAST_MODE.conveyorA, 0.0);
        assertEquals(85, PowerState.PRIORITIZE_INTAKE.intakeA, 0.0);
        assertEquals(10, PowerState.PRIORITIZE_INTAKE.tableDriveA, 0.0);
        for (PowerState s : PowerState.values()) {
            assertEquals(s == PowerState.TURBO ? 70.0 : s == PowerState.AUTO_FIRST_SEGMENT ? 60.0 : 40.0,
                    s.driveSupplyA(), 0.0, s.name());
        }
    }

    @Test
    void autoTravelGivesDriveItsCurrentAndScoringCutsDriveBeforeRaisingTransport() {
        PowerManager pm = new PowerManager(recordingChannels(), Runnable::run);
        pm.request(PowerState.AUTO_FIRST_SEGMENT);
        assertTrue(writes.contains("DRIVE=60"));
        writes.clear();
        pm.request(PowerState.SCORING);
        assertTrue(writes.indexOf("DRIVE=40") < writes.indexOf("FEEDER=22"));
        assertTrue(writes.indexOf("DRIVE=40") < writes.indexOf("CONVEYOR=20"));
        assertEquals(PowerState.SCORING, pm.applied());
    }

    @Test
    void theFirstLoopWritesIdleToEveryLoadAndLaterStatesOnlyWhatChanged() {
        PowerManager pm = new PowerManager(recordingChannels(), Runnable::run);
        pm.periodic();
        assertEquals(List.of("SHOOTER=50", "INTAKE=50", "DEPLOY=25", "HOOD=40", "FEEDER=10", "CONVEYOR=10", "DRIVE=40"),
                writes);
        assertEquals(PowerState.IDLE, pm.applied());
        writes.clear();
        pm.request(PowerState.SCORING);
        assertEquals(List.of("INTAKE=20", "DEPLOY=15", "FEEDER=22", "CONVEYOR=20"), writes);
        writes.clear();
        pm.periodic();
        assertEquals(List.of(), writes, "no change, no writes");
    }

    @Test
    void turboLaysOverTheRequestAndLettingGoGivesTheRequestBack() {
        PowerManager pm = new PowerManager(recordingChannels(), Runnable::run);
        pm.request(PowerState.SCORING);
        writes.clear();
        pm.setTurbo(true);
        assertEquals(PowerState.TURBO, pm.target());
        // The cuts first, then the raises: the drive gets its 70 A only once the mechanisms have given theirs up.
        assertEquals(List.of("SHOOTER=30", "INTAKE=5", "HOOD=10", "FEEDER=10", "CONVEYOR=10", "DEPLOY=18", "DRIVE=70"),
                writes);
        writes.clear();
        pm.request(PowerState.FEEDING);
        assertEquals(List.of(), writes, "the request waits under turbo");
        pm.setTurbo(false);
        // Back to what was requested meanwhile, feeding - not IDLE, where 581 lands.
        assertEquals(PowerState.FEEDING, pm.applied());
        // And back: the drive gives up its turbo before the mechanisms get theirs.
        assertEquals(List.of("DEPLOY=15", "DRIVE=40", "SHOOTER=50", "INTAKE=20", "HOOD=40", "FEEDER=33", "CONVEYOR=30"),
                writes);
    }

    @Test
    void turboWinsOverTheIntakePriority() {
        PowerManager pm = new PowerManager(recordingChannels(), Runnable::run);
        pm.setPrioritizeIntake(true);
        assertEquals(PowerState.PRIORITIZE_INTAKE, pm.target());
        pm.setTurbo(true);
        assertEquals(PowerState.TURBO, pm.target());
        pm.setTurbo(false);
        assertEquals(PowerState.PRIORITIZE_INTAKE, pm.target());
        pm.setPrioritizeIntake(false);
        assertEquals(PowerState.IDLE, pm.target());
    }

    @Test
    void requestsFasterThanTheWritesLeaveOnlyTheNewestToWrite() {
        Queue<Runnable> later = new ArrayDeque<>();
        PowerManager pm = new PowerManager(recordingChannels(), later::add);
        pm.request(PowerState.SCORING);
        pm.request(PowerState.BEAST_MODE);
        pm.request(PowerState.FEEDING_FAR);
        assertEquals(1, later.size(), "one pass of the writer, not three");
        assertNull(pm.applied());
        later.poll().run();
        assertEquals(PowerState.FEEDING_FAR, pm.applied());
        assertEquals(List.of("SHOOTER=50", "INTAKE=20", "DEPLOY=15", "HOOD=40", "FEEDER=16", "CONVEYOR=15", "DRIVE=40"),
                writes);
    }

    @Test
    void aFailedWriteLeavesTheOthersAndIsTriedAgainASecondLater() {
        boolean[] intakeFails = {true};
        Map<Load, Channel> channels = recordingChannels();
        Channel record = channels.get(Load.INTAKE);
        channels.put(Load.INTAKE, amps -> {
            if (intakeFails[0]) {
                throw new IllegalStateException("no acknowledgement");
            }
            record.applySupplyLimit(amps);
        });
        PowerManager pm = new PowerManager(channels, Runnable::run);
        pm.setTurbo(true);
        assertEquals(1, pm.failures());
        assertTrue(writes.contains("DRIVE=70"), "the drive still gets its turbo");
        writes.clear();
        intakeFails[0] = false;
        for (int i = 0; i < PowerManager.RETRY_LOOPS - 1; i++) {
            pm.periodic();
        }
        assertEquals(List.of(), writes, "not every loop");
        pm.periodic();
        assertEquals(List.of("INTAKE=5"), writes, "a second later, only what failed");
    }
}
