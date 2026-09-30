package frc.robot.localization;

import frc.lib.catalyst.logging.CatalystLog;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.networktables.DoubleArrayPublisher;
import org.wpilib.networktables.DoubleArraySubscriber;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;

/**
 * 581's hub-tag mode ({@code comp-bot/.../vision/Vision.java}, {@code Limelight.java}): while the
 * robot scores, every camera is told to solve from our own hub's eight tags and nothing else, so the
 * pose the shot is aimed from comes from the tags nearest the target and no far tag can pull it away
 * mid-shot. Outside a shot every camera uses all 32 tags.
 *
 * <p>As 581 does, the switch waits for a hub tag to be in view (debounced) - asking cameras that
 * see no hub tag to use only hub tags would leave them blind. Until then they keep all tags.
 *
 * <p>The filter is Limelight's own {@code fiducial_id_filters_set}, written to each camera's table.
 * Catalyst has no tag filter of its own, so nothing else writes that key. Written only when the mode
 * changes; the value stays on the NetworkTables server, so a camera that reboots picks it up again.
 */
public final class HubTagMode {

  /** 581's hub tags, red and blue (their Limelight.RED_HUB_TAGS_SET / BLUE_HUB_TAGS_SET). */
  static final Set<Integer> RED_HUB_TAGS = Set.of(2, 3, 4, 5, 8, 9, 10, 11);

  static final Set<Integer> BLUE_HUB_TAGS = Set.of(18, 19, 20, 21, 24, 25, 26, 27);

  /** Every tag on the 2026 field. */
  static final double[] ALL_TAGS = range(1, 32);

  /** Limelight's rawfiducials: seven numbers per tag, the id first. */
  private static final int RAW_FIDUCIAL_STRIDE = 7;

  public enum Mode {
    ALL_TAGS,
    WAITING_FOR_HUB_TAGS,
    HUB_TAGS
  }

  private final List<DoubleArrayPublisher> filters = new ArrayList<>();
  private final List<DoubleArraySubscriber> raw = new ArrayList<>();
  private final Debouncer seeingHubTag = new Debouncer(0.1, DebounceType.kBoth);
  private Mode mode = Mode.ALL_TAGS;
  private double[] written;

  /** @param cameraNames the cameras' NetworkTables names, e.g. {@code limelight-shooter} */
  public HubTagMode(List<String> cameraNames) {
    for (String name : cameraNames) {
      NetworkTable table = NetworkTableInstance.getDefault().getTable(name);
      filters.add(table.getDoubleArrayTopic("fiducial_id_filters_set").publish());
      raw.add(table.getDoubleArrayTopic("rawfiducials").subscribe(new double[0]));
    }
    write(ALL_TAGS);
  }

  /**
   * Once a loop.
   *
   * @param wanted the robot is scoring into the hub
   * @param enabled the pit switch (UseHubTagMode)
   * @param red our alliance
   */
  public void update(boolean wanted, boolean enabled, boolean red) {
    Set<Integer> hub = red ? RED_HUB_TAGS : BLUE_HUB_TAGS;
    boolean seeing = false;
    for (DoubleArraySubscriber s : raw) {
      seeing |= seesAny(s.get(), hub);
    }
    boolean seen = seeingHubTag.calculate(seeing);

    mode = next(wanted && enabled, seen);
    write(mode == Mode.HUB_TAGS ? toArray(hub) : ALL_TAGS);
    CatalystLog.log("Numbers/Vision/TagMode", mode.name());
    CatalystLog.log("Numbers/Vision/SeeingHubTag", seen);
  }

  public Mode mode() {
    return mode;
  }

  /** The mode for a robot that {@code wants} hub tags and has {@code seen} one, debounced. */
  static Mode next(boolean wants, boolean seen) {
    if (!wants) {
      return Mode.ALL_TAGS;
    }
    return seen ? Mode.HUB_TAGS : Mode.WAITING_FOR_HUB_TAGS;
  }

  /** Whether a rawfiducials array holds one of {@code tags}. */
  static boolean seesAny(double[] rawFiducials, Set<Integer> tags) {
    for (int i = 0; i + RAW_FIDUCIAL_STRIDE <= rawFiducials.length; i += RAW_FIDUCIAL_STRIDE) {
      if (tags.contains((int) Math.round(rawFiducials[i]))) {
        return true;
      }
    }
    return false;
  }

  private void write(double[] ids) {
    if (java.util.Arrays.equals(ids, written)) {
      return;
    }
    written = ids;
    for (DoubleArrayPublisher p : filters) {
      p.set(ids);
    }
  }

  static double[] toArray(Set<Integer> tags) {
    return tags.stream().sorted().mapToDouble(Integer::doubleValue).toArray();
  }

  private static double[] range(int from, int to) {
    double[] ids = new double[to - from + 1];
    for (int i = 0; i < ids.length; i++) {
      ids[i] = from + i;
    }
    return ids;
  }
}
