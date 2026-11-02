package frc.robot;

import frc.lib.catalyst.util.AutoSelector;
import java.util.Arrays;
import org.wpilib.networktables.*;
import org.wpilib.tunable.Tunables;

/** Preserve the Console/Tab chooser contract over alpha-7's robust Tunables topics. */
final class AutoChooserBridge implements AutoCloseable {
  private final AutoSelector selector;
  private final String chooserKey;
  private boolean chooserPublished;
  private final StringArraySubscriber options;
  private final StringSubscriber defaultChoice;
  private final StringSubscriber requests;
  private final StringArrayPublisher consoleOptions;
  private final StringPublisher consoleDefault;
  private final StringPublisher consoleSelected;
  private final StringPublisher consoleActive;
  private final StringPublisher tune;

  AutoChooserBridge(NetworkTableInstance nt, String key, AutoSelector selector) {
    this.selector = selector;
    this.chooserKey = key;
    NetworkTable source = nt.getTable("Tunables").getSubTable(key);
    NetworkTable console = nt.getTable(key);
    options = source.getStringArrayTopic("options").subscribe(new String[0]);
    defaultChoice = source.getStringTopic("default").subscribe("");
    consoleOptions = console.getStringArrayTopic("options").publish();
    consoleDefault = console.getStringTopic("default").publish();
    consoleSelected = console.getStringTopic("selected").publish();
    consoleActive = console.getStringTopic("active").publish();
    requests = console.getStringTopic("selected").subscribe("",
        PubSubOption.excludePublisher(consoleSelected));
    // Selectable's selected option is ROBUST: writes go to /tune, feedback to /value.
    tune = source.getSubTable("selected").getStringTopic("tune").publish();
  }

  void update() {
    String[] choices = options.get();
    // Numbers can be constructed before RobotBase registers its Tunables backend.
    // A publication rejected then is not retained by the framework for migration.
    if (!chooserPublished) {
      chooserPublished = choices.length > 0 || Tunables.publish(chooserKey, selector.getChooser());
      choices = options.get();
    }
    for (var request : requests.readQueue()) {
      if (Arrays.asList(choices).contains(request.value)) tune.set(request.value);
    }
    consoleOptions.set(choices);
    consoleDefault.set(defaultChoice.get());
    String resolved = selector.getSelectedName();
    consoleSelected.set(resolved);
    consoleActive.set(resolved);
  }

  @Override public void close() {
    options.close(); defaultChoice.close(); requests.close(); consoleOptions.close();
    consoleDefault.close(); consoleSelected.close(); consoleActive.close(); tune.close();
  }
}
