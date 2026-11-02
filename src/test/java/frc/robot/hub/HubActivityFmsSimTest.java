package frc.robot.hub;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.config.DSOptions;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/** Real alpha7 DS/MatchState input flow through HubActivity, without any actuators or network. */
class HubActivityFmsSimTest {
  @BeforeAll static void initializeHal() { assertTrue(HAL.initialize()); }

  @BeforeEach void prepare() {
    SimHooks.pauseTiming();
    DriverStationSim.resetData();
    // Initialize defaults before explicitly selecting the behavior exercised by these tests.
    DSOptions.USE_HUB_STATE.getAsBoolean();
    var nt = NetworkTableInstance.getDefault();
    nt.getEntry("/DSOptions/UseHubState").setBoolean(true);
    nt.getEntry("/DSOptions/UseTeleopTimer").setBoolean(true);
    nt.getEntry("/DSOptions/PitFunctionality").setBoolean(false);
    nt.getEntry("/DSOptions/DefaultWonAuto").setBoolean(true);
  }

  @AfterEach void finish() {
    DriverStationSim.setEnabled(false);
    DriverStationSim.setFmsAttached(false);
    DriverStationSim.setGameData("");
    DriverStationSim.notifyNewData();
    SimHooks.resumeTiming();
  }

  private HubActivity teleop(AllianceStationID station, String data, double remaining) {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setFmsAttached(true);
    DriverStationSim.setAllianceStationId(station);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setGameData(data);
    DriverStationSim.setMatchTime(remaining);
    DriverStationSim.notifyNewData(); // alpha7 refreshes DriverStationBackend synchronously.
    assertTrue(RobotState.isTeleopEnabled());
    assertTrue(RobotState.isFMSAttached());
    assertEquals(data, MatchState.getGameData().orElseThrow());
    assertEquals(remaining, MatchState.getMatchTime(), 1e-9);
    HubActivity hub = new HubActivity();
    hub.teleopInit();
    hub.periodic();
    return hub;
  }

  private void advance(HubActivity hub, double seconds, double remaining) {
    SimHooks.stepTimingAsync(seconds);
    DriverStationSim.setMatchTime(remaining);
    DriverStationSim.notifyNewData();
    hub.periodic();
  }

  @Test void bothAllianceMessagesReachTheRealParserAndLiveClockCanHoldAnInactiveShift() {
    for (AllianceStationID station : new AllianceStationID[] {AllianceStationID.RED_1, AllianceStationID.BLUE_1}) {
      boolean red = station == AllianceStationID.RED_1;
      for (String data : new String[] {"R", "B"}) {
        HubActivity hub = teleop(station, data, 123); // elapsed40, inside SHIFT1.
        assertEquals(red ? Alliance.RED : Alliance.BLUE, MatchState.getAlliance().orElseThrow());
        boolean won = data.equals("R") == red;
        assertEquals(won, hub.winner().wonAuto().orElseThrow());
        assertEquals(HubActivity.WinnerSource.FMS, hub.winner().source());
        assertTrue(hub.willBeActiveIn(1.2), "one clock sample alone cannot authorize a hold");
        advance(hub, 1, 122);
        assertEquals(!won, hub.willBeActiveIn(1.2),
            "a live reliable winner's hub is inactive in SHIFT1; the other's is active");
      }
    }
  }

  @Test void missingMalformedWinnerOrUnknownAllianceCannotHoldTheActualPeriodicGate() {
    HubActivity hub = teleop(AllianceStationID.RED_1, "R", 123);
    advance(hub, 1, 122);
    assertFalse(hub.willBeActiveIn(1.2));
    for (String missing : new String[] {"", "Rgarbage", "RED", "?"}) {
      DriverStationSim.setGameData(missing);
      DriverStationSim.notifyNewData();
      hub.periodic();
      assertEquals(HubActivity.WinnerSource.UNKNOWN, hub.winner().source());
      assertTrue(hub.willBeActiveIn(1.2));
    }
    DriverStationSim.setGameData("R");
    DriverStationSim.setAllianceStationId(AllianceStationID.UNKNOWN);
    DriverStationSim.notifyNewData();
    hub.periodic();
    assertTrue(MatchState.getAlliance().isEmpty());
    assertTrue(hub.willBeActiveIn(1.2));
    DriverStationSim.setAllianceStationId(AllianceStationID.RED_1);
    DriverStationSim.notifyNewData();
    hub.periodic();
    assertFalse(hub.willBeActiveIn(1.2), "restoring the same real winner need not invent a contradiction");
  }

  @Test void fmsDropOpensForEitherSimDefaultAndGoodAdvancingPacketsRecoverTheRealSchedule() {
    HubActivity hub = teleop(AllianceStationID.RED_1, "R", 123);
    advance(hub, 1, 122);
    assertFalse(hub.willBeActiveIn(1.2));
    double remaining = 122;
    for (boolean simDefault : new boolean[] {false, true}) {
      NetworkTableInstance.getDefault().getEntry("/DSOptions/DefaultWonAuto").setBoolean(simDefault);
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.notifyNewData();
      hub.periodic();
      assertEquals(HubActivity.WinnerSource.UNKNOWN, hub.winner().source(),
          "losing simulated FMS must not substitute a guessed simulation winner");
      assertTrue(hub.willBeActiveIn(1.2));
      DriverStationSim.setFmsAttached(true);
      DriverStationSim.notifyNewData();
      hub.periodic();
      assertTrue(hub.willBeActiveIn(1.2));
      advance(hub, 1, --remaining);
      assertTrue(hub.willBeActiveIn(1.2), "recovery requires a consistent sequence");
      advance(hub, 1, --remaining);
      assertFalse(hub.willBeActiveIn(1.2));
    }
  }

  @Test void newAutoResetsContradictionAndPredictedArrivalOpensBeforeTheActualHubActivates() {
    HubActivity hub = teleop(AllianceStationID.RED_1, "R", 123);
    advance(hub, 1, 122);
    assertFalse(hub.willBeActiveIn(1.2));
    DriverStationSim.setGameData("B");
    DriverStationSim.notifyNewData();
    hub.periodic();
    assertEquals(HubActivity.WinnerSource.UNKNOWN, hub.winner().source());
    assertTrue(hub.willBeActiveIn(1.2));

    DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
    DriverStationSim.setGameData("B"); // Retained prior result must not latch in the new AUTO.
    DriverStationSim.setMatchTime(20);
    DriverStationSim.notifyNewData();
    hub.autonomousInit();
    hub.periodic();
    assertEquals(HubActivity.WinnerSource.UNKNOWN, hub.winner().source());
    assertTrue(hub.willBeActiveIn(1.2));
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setGameData("R");
    DriverStationSim.setMatchTime(140);
    DriverStationSim.notifyNewData();
    hub.teleopInit();
    hub.periodic();
    advance(hub, 1, 139);
    assertTrue(hub.winner().wonAuto().orElseThrow());
    advance(hub, 31, 108); // elapsed55.
    assertFalse(hub.willBeActiveIn(1.2));
    advance(hub, 1, 107); // elapsed56.
    advance(hub, .79, 107); // Same valid FMS second, smooth local fractional time.
    assertFalse(hub.willBeActiveIn(1.2));
    assertTrue(hub.willBeActiveIn(1.5), "a longer flight can already arrive in the next active shift");
    advance(hub, .02, 107);
    assertFalse(hub.isHubActive(), "the actual hub has not activated yet");
    assertTrue(hub.willBeActiveIn(1.2), "calculated arrival opens at58s without a new button press");
  }
}
