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
 * Hub-tag priority, built on 581's hub-tag mode ({@code comp-bot/.../vision/Vision.java}): whenever a
 * camera sees our hub's tags, one camera - the shooter camera when it can - becomes the leader and
 * solves from those eight tags alone, and the other cameras pause, so the pose has a single source
 * next to the target, as on the practice field where only hub tags were installed. The CAMIS logs
 * showed each camera steady on its own (1.5-3.5 cm fix to fix) but 30 cm jumps once cameras on
 * different tags were mixed. A leader that loses the hub is held for {@link #HOLD_SECONDS}; then
 * every camera searches on hub tags alone and the first to see one leads, so a handover never mixes
 * in other field tags. Only when no camera has seen the hub for {@link #SEARCH_SECONDS} more does
 * every camera return to all 32 tags. In CAMIS Q17 and Q22, none of 39 leader losses recovered
 * within a 0.75 s hold, and the all-tag release windows that followed stepped the pose up to 108 cm.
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

  /** A filter no field tag matches: a paused camera contributes no pose. */
  static final double[] NO_TAGS = {0};

  /** Limelight's rawfiducials: seven numbers per tag, the id first. */
  private static final int RAW_FIDUCIAL_STRIDE = 7;

  public enum Mode {
    ALL_TAGS,
    WAITING_FOR_HUB_TAGS,
    HUB_TAGS,
    /** The leader lost the hub: every camera on hub tags only, the first to see one leads. */
    HUB_SEARCH
  }

  private final List<DoubleArrayPublisher> filters = new ArrayList<>();
  private final List<DoubleArraySubscriber> raw = new ArrayList<>();
  private final List<Boolean> hubFiltered = new ArrayList<>();
  /** A leader keeps its hold through a single dropped frame; a turned-away leader hands over soon. */
  static final double HOLD_SECONDS = .3;

  /** After the hold, how long every camera searches on hub tags before all field tags return. */
  static final double SEARCH_SECONDS = 1.0;

  private final Debouncer seeingHubTag = new Debouncer(0.1, DebounceType.RISING);
  private long lastSeenNanos = Long.MIN_VALUE;
  private Mode mode = Mode.ALL_TAGS;
  private int leader = -1;
  private double[] written;

  /** @param cameraNames the cameras' NetworkTables names, e.g. {@code limelight-shooter} */
  public HubTagMode(List<String> cameraNames) {
    this(cameraNames, Set.copyOf(cameraNames));
  }

  /**
   * Only {@code hubFilteredNames} may lead, earliest in {@code cameraNames} first; the others keep
   * all tags throughout.
   */
  public HubTagMode(List<String> cameraNames, Set<String> hubFilteredNames) {
    for (String name : cameraNames) {
      NetworkTable table = NetworkTableInstance.getDefault().getTable(name);
      filters.add(table.getDoubleArrayTopic("fiducial_id_filters_set").publish());
      raw.add(table.getDoubleArrayTopic("rawfiducials").subscribe(new double[0]));
      hubFiltered.add(hubFilteredNames.contains(name));
    }
    write(BLUE_HUB_TAGS);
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
    int firstSeeing = -1;
    boolean leaderSees = false;
    Set<Integer> visible = new java.util.TreeSet<>();
    long nowNanos = org.wpilib.networktables.NetworkTablesJNI.now();
    for (int camera = 0; camera < raw.size(); camera++) {
      DoubleArraySubscriber s = raw.get(camera);
      var frame = s.getAtomic();
      if (freshFrame(nowNanos, frame.timestamp)) {
        // A retained detector record is not evidence that the camera still sees a hub tag.
        // Selection and visibility diagnostics must use the same fresh observation.
        boolean sees = hubFiltered.get(camera) && seesAny(frame.value, hub);
        if (sees && firstSeeing < 0) firstSeeing = camera;
        if (sees && camera == leader) leaderSees = true;
        for (double id : visibleHubIds(frame.value, hub)) visible.add((int) id);
      }
    }
    boolean leading = mode == Mode.HUB_TAGS && leader >= 0;
    // Only the leader's own sightings keep its hold; paused cameras cannot take over mid-shot.
    boolean seeing = leading ? leaderSees : firstSeeing >= 0;
    boolean rising = seeingHubTag.calculate(seeing);
    if (seeing) lastSeenNanos = nowNanos;
    double sinceSeen = lastSeenNanos == Long.MIN_VALUE ? Double.POSITIVE_INFINITY
        : (nowNanos - lastSeenNanos) / 1e9;
    boolean held = leading && sinceSeen <= HOLD_SECONDS;
    boolean searching = (leading || mode == Mode.HUB_SEARCH) && sinceSeen <= HOLD_SECONDS + SEARCH_SECONDS;

    Mode previous = mode;
    if (!(wanted && enabled)) {
      mode = Mode.ALL_TAGS;
    } else if (held) {
      mode = Mode.HUB_TAGS;
    } else if (rising && firstSeeing >= 0) {
      mode = Mode.HUB_TAGS;
      if (!leading) leader = firstSeeing; // A new leader only when none holds.
    } else if (searching) {
      mode = Mode.HUB_SEARCH;
    } else {
      mode = Mode.WAITING_FOR_HUB_TAGS;
    }
    if (mode != Mode.HUB_TAGS) {
      leader = -1;
    } else if (leader < 0 || previous != Mode.HUB_TAGS && firstSeeing >= 0) {
      leader = firstSeeing >= 0 ? firstSeeing : leader;
    }
    boolean seen = held || mode == Mode.HUB_TAGS;
    write(hub);
    CatalystLog.log("Numbers/Vision/TagMode", mode.name());
    CatalystLog.log("Numbers/Vision/HubLeader", leader >= 0 ? (double) leader : -1.0);
    CatalystLog.log("Numbers/Vision/SeeingHubTag", seen);
    CatalystLog.log("Numbers/Vision/AllowedTagIds",
        mode == Mode.HUB_TAGS || mode == Mode.HUB_SEARCH ? toArray(hub) : ALL_TAGS);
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

  /** Leader on hub tags with the others paused; every camera on hub tags; or all on all tags. */
  private void write(Set<Integer> hub) {
    double[] hubIds = toArray(hub);
    double[] signature = new double[filters.size() + 2];
    signature[0] = mode.ordinal();
    signature[filters.size() + 1] = hub == RED_HUB_TAGS ? 1 : 0;
    for (int camera = 0; camera < filters.size(); camera++) signature[camera + 1] = camera == leader ? 1 : 0;
    if (java.util.Arrays.equals(signature, written)) {
      return;
    }
    written = signature;
    for (int camera = 0; camera < filters.size(); camera++) {
      double[] ids;
      if (!hubFiltered.get(camera) || mode == Mode.ALL_TAGS || mode == Mode.WAITING_FOR_HUB_TAGS) {
        ids = ALL_TAGS;
      } else if (mode == Mode.HUB_SEARCH) {
        ids = hubIds;
      } else {
        ids = camera == leader ? hubIds : NO_TAGS;
      }
      filters.get(camera).set(ids);
    }
  }

  /** The leading camera's index in the constructor's list, or -1 outside hub priority. */
  public int leader() {
    return leader;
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
