package frc.robot.intake;

import static org.junit.jupiter.api.Assertions.*;

import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import frc.robot.conveyor.Conveyor;
import frc.robot.deploy.Deploy;
import frc.robot.feeder.Feeder;
import frc.robot.managers.HopperManager;
import frc.robot.managers.HopperManagerState;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;

/** Real hopper automatic collection drives the native motor's bounded recovery, not a stub. */
class IntakeAutoRecoveryTest {
    private static class HomedDeploy extends Deploy {
        @Override public boolean hasHomed() { return true; }
        @Override public void setLengthInches(double inches) {}
        @Override public void periodic() {}
    }

    @Test void fullHopperAutoCollectionKeepsThreeAttemptBudgetAndResetsOnlyWhenCollectionEnds() throws Exception {
        assertTrue(HAL.initialize());
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        Thread.sleep(100);
        double[] now = {0};
        Intake.MotorLoad[] load = {new Intake.MotorLoad(70, 12, true)};
        Intake intake = new Intake(() -> now[0], () -> true, () -> load[0]);
        var hopper = new HopperManager(new HomedDeploy(), intake, new Conveyor(), new Feeder(),
                () -> true, () -> true);
        var nt = NetworkTableInstance.getDefault();
        nt.getEntry(Intake.COLLECTION_VOLTS_KEY).setDouble(Intake.DEFAULT_COLLECTION_VOLTS);
        hopper.setOperatorWantsStow(false);
        hopper.setAutonomousCollectionRequested(true);
        int reversePulses = 0;
        boolean wasReversing = false;
        boolean sawStopping = false, sawSettling = false;
        try {
            for (int i = 0; i <= 250; i++) {
                now[0] = i * .02;
                if (i == 16) load[0] = new Intake.MotorLoad(0, 60, true);
                // RobotManager's idle/warmup coordination repeats requests every loop too.
                hopper.idleRequest();
                hopper.periodic();
                intake.periodic();
                assertEquals(HopperManagerState.INTAKING, hopper.getState());
                var request = intake.getMechanism().getMotor().getTalonFX().getAppliedControl();
                boolean reversing = request instanceof VoltageOut v && v.Output == -4;
                if (reversing && !wasReversing) reversePulses++;
                wasReversing = reversing;
                String phase = nt.getEntry("/Catalyst/Numbers/Intake/JamRecoveryPhase").getString("");
                sawStopping |= phase.equals("STOPPING");
                sawSettling |= phase.equals("SETTLING");
                var follower = assertInstanceOf(com.ctre.phoenix6.controls.Follower.class,
                        intake.getMechanism().getMotor().getFollowerTalonFX().getAppliedControl());
                assertEquals(50, follower.LeaderID);
                assertEquals(com.ctre.phoenix6.signals.MotorAlignmentValue.Opposed, follower.MotorAlignment);
            }
            assertTrue(sawStopping && sawSettling, "auto retains neutral stop and settle phases");
            assertEquals(3, reversePulses, "per-loop idle coordination must not reset the retry budget");
            assertEquals("LOCKED", nt.getEntry("/Catalyst/Numbers/Intake/JamRecoveryPhase").getString(""));
            assertEquals(3, nt.getEntry("/Catalyst/Numbers/Intake/JamRecoveryAttempts").getDouble(-1));
            assertInstanceOf(NeutralOut.class, intake.getMechanism().getMotor().getTalonFX().getAppliedControl());
            hopper.setAutonomousCollectionRequested(false);
            now[0] += .02;
            hopper.periodic();
            assertEquals(HopperManagerState.IDLE_DEPLOYED, hopper.getState());
            assertEquals(0, nt.getEntry("/Catalyst/Numbers/Intake/JamRecoveryAttempts").getDouble(-1));
            hopper.setAutonomousCollectionRequested(true);
            load[0] = new Intake.MotorLoad(70, 12, true);
            now[0] += .02;
            hopper.periodic();
            var forward = assertInstanceOf(VoltageOut.class,
                    intake.getMechanism().getMotor().getTalonFX().getAppliedControl());
            assertEquals(Intake.DEFAULT_COLLECTION_VOLTS * Intake.COLLECTION_OUTPUT_SCALE, forward.Output, 1e-9);
        } finally {
            hopper.setAutonomousCollectionRequested(false);
            intake.idle();
            DriverStationSim.setEnabled(false);
            DriverStationSim.notifyNewData();
        }
    }
}
