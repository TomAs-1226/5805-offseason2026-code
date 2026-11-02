package frc.robot;

import frc.lib.catalyst.command.Commands;
import frc.lib.catalyst.util.AutoSelector;
import org.junit.jupiter.api.Test;
import org.wpilib.backend.NetworkTablesTunableBackend;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.tunable.TunableRegistry;
import static org.junit.jupiter.api.Assertions.*;

class AutoChooserBridgeTest {
  @Test void consoleSelectionsReachTheRealRobustAlpha7Chooser() throws Exception {
    verifyBridge(true);
  }
  @Test void chooserCreatedBeforeRobotBaseStillPublishesAfterBackendRegistration() throws Exception {
    verifyBridge(false);
  }
  private void verifyBridge(boolean registerFirst) throws Exception {
    TunableRegistry.reset();
    try (var nt = NetworkTableInstance.create()) {
      nt.startLocal();
      if (registerFirst) TunableRegistry.registerBackend("", new NetworkTablesTunableBackend(nt,"/Tunables"));
      AutoSelector selector = new AutoSelector().addCustom("Taxi", Commands::none);
      try (var bridge = new AutoChooserBridge(nt,"Auto Selector",selector);
           var picker = nt.getTable("Auto Selector").getStringTopic("selected").publish()) {
        if (!registerFirst) TunableRegistry.registerBackend("", new NetworkTablesTunableBackend(nt,"/Tunables"));
        // The framework updates dirty tunables each loop after options are added.
        TunableRegistry.update();
        bridge.update();
        assertArrayEquals(new String[] {"Do Nothing","Taxi"},
            nt.getTable("Auto Selector").getEntry("options").getStringArray(new String[0]));
        picker.set("Do Nothing");
        for (int i=0;i<20 && !selector.getSelectedName().equals("Do Nothing");i++) {
          bridge.update(); TunableRegistry.update(); Thread.sleep(10);
        }
        assertEquals("Do Nothing",selector.getSelectedName());
        bridge.update();
        assertEquals("Do Nothing",nt.getTable("Auto Selector").getEntry("active").getString(""));
        picker.set("Unknown stale choice");
        bridge.update(); TunableRegistry.update();
        assertEquals("Do Nothing",selector.getSelectedName());
      } finally { TunableRegistry.reset(); }
    }
  }
}
