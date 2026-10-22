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
 * robot scores, the selected scoring camera is told to solve from our own hub's eight tags, so the
 * pose the shot is aimed from comes from the tags nearest the target and no far tag can pull it away
 * mid-shot. Side localization cameras keep all 32 tags; outside a shot every camera does too.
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
  private final List<Boolean> hubFiltered = new ArrayList<>();
  private final Debouncer seeingHubTag = new Debouncer(0.1, DebounceType.BOTH);
  private Mode mode = Mode.ALL_TAGS;
  private double[] written;

  /** @param cameraNames the cameras' NetworkTables names, e.g. {@code limelight-shooter} */
  public HubTagMode(List<String> cameraNames) {
    this(cameraNames, Set.copyOf(cameraNames));
  }

  /** Only selected cameras narrow to hub tags; side localization cameras retain global tags. */
  public HubTagMode(List<String> cameraNames, Set<String> hubFilteredNames) {
    for (String name : cameraNames) {
      NetworkTable table = NetworkTableInstance.getDefault().getTable(name);
      filters.add(table.getDoubleArrayTopic("fiducial_id_filters_set").publish());
      raw.add(table.getDoubleArrayTopic("rawfiducials").subscribe(new double[0]));
      hubFiltered.add(hubFilteredNames.contains(name));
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
    Set<Integer> visible = new java.util.TreeSet<>();
    long nowNanos = org.wpilib.networktables.NetworkTablesJNI.now();
    for (int camera = 0; camera < raw.size(); camera++) {
      DoubleArraySubscriber s = raw.get(camera);
      var frame = s.getAtomic();
      if (freshFrame(nowNanos, frame.timestamp)) {
        // A retained detector record is not evidence that the camera still sees a hub tag.
        // Selection and visibility diagnostics must use the same fresh observation.
        seeing |= hubFiltered.get(camera) && seesAny(frame.value, hub);
        for (double id : visibleHubIds(frame.value, hub)) visible.add((int) id);
      }
    }
    boolean seen = seeingHubTag.calculate(seeing);

    mode = next(wanted && enabled, seen);
    write(mode == Mode.HUB_TAGS ? toArray(hub) : ALL_TAGS);
    CatalystLog.log("Numbers/Vision/TagMode", mode.name());
    CatalystLog.log("Numbers/Vision/SeeingHubTag", seen);
    CatalystLog.log("Numbers/Vision/AllowedTagIds", written);
    // Raw detector visibility is distinct from the fused pose's Vision/<camera>/TagCount.
    CatalystLog.log("Numbers/Vision/VisibleRawHubTagIds", toArray(visible));
    CatalystLog.log("Numbers/Vision/VisibleRawHubTagCount", (double) visible.size());
  }

  public Mode mode() {
    return mode;
  }

  /** Installed WPILib 2027 NT timestamps and now() both use the local nanosecond clock. */
  static boolean freshFrame(long nowNanos, long timestampNanos) {
    double ageSeconds = (nowNanos - timestampNanos) / 1e9;
    return timestampNanos > 0 && Double.isFinite(ageSeconds)
        && ageSeconds >= 0 && ageSeconds <= .25;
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

  /** Unique valid hub IDs across all complete raw records, independent of primary-tag ordering. */
  static double[] visibleHubIds(double[] rawFiducials, Set<Integer> tags) {
    Set<Integer> visible = new java.util.TreeSet<>();
    for (int i = 0; i + RAW_FIDUCIAL_STRIDE <= rawFiducials.length; i += RAW_FIDUCIAL_STRIDE) {
      double id = rawFiducials[i];
      if (Double.isFinite(id) && id == Math.rint(id) && tags.contains((int) id)) {
        visible.add((int) id);
      }
    }
    return toArray(visible);
  }

  private void write(double[] ids) {
    if (java.util.Arrays.equals(ids, written)) {
      return;
    }
    written = ids;
    for (int camera = 0; camera < filters.size(); camera++) {
      filters.get(camera).set(hubFiltered.get(camera) ? ids : ALL_TAGS);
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
