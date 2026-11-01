package frc.robot.localization;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class HubTagModeAndSteadinessTest {
  @Test void hubPriorityNarrowsEveryCameraToHubTagsOnceAHubTagIsSeen() throws Exception {
    assertTrue(org.wpilib.hardware.hal.HAL.initialize());
    org.wpilib.simulation.SimHooks.resumeTiming();
    var nt=org.wpilib.networktables.NetworkTableInstance.getDefault();
    var names=java.util.List.of("limelight-test-rear-global","limelight-test-left-global","limelight-test-right-global");
    var mode=new HubTagMode(names); // As Numbers builds it: every camera takes the hub priority.
    for(int i=0;i<2;i++) {
      nt.getTable(names.get(0)).getEntry("rawfiducials").setDoubleArray(new double[]{20,i*.01,0,1,3,3,0});
      nt.getTable(names.get(1)).getEntry("rawfiducials").setDoubleArray(new double[]{14,i*.01,0,1,3,3,0});
      nt.flush();Thread.sleep(5);
      mode.update(true,true,false); // Numbers asks for hub priority every loop.
      if(i==0) Thread.sleep(120);
    }
    assertEquals(HubTagMode.Mode.HUB_TAGS,mode.mode());
    assertArrayEquals(HubTagMode.toArray(HubTagMode.BLUE_HUB_TAGS),
        nt.getTable(names.get(0)).getEntry("fiducial_id_filters_set").getDoubleArray(new double[0]));
    assertEquals(0,mode.leader(),"the shooter camera, first in the list, leads");
    for(String side:names.subList(1,3))
      assertArrayEquals(HubTagMode.NO_TAGS,
          nt.getTable(side).getEntry("fiducial_id_filters_set").getDoubleArray(new double[0]),
          "a side camera on tag 14 pauses instead of pulling the pose away from the leader");
    mode.update(false,true,false);
    assertArrayEquals(HubTagMode.ALL_TAGS,
        nt.getTable(names.get(0)).getEntry("fiducial_id_filters_set").getDoubleArray(new double[0]));
  }

  @Test void aSideCameraLeadsWhenItAloneSeesTheHubAndTheOthersPause() throws Exception {
    assertTrue(org.wpilib.hardware.hal.HAL.initialize());
    org.wpilib.simulation.SimHooks.resumeTiming();
    var nt=org.wpilib.networktables.NetworkTableInstance.getDefault();
    var names=java.util.List.of("limelight-test-rear-lead","limelight-test-left-lead","limelight-test-right-lead");
    var mode=new HubTagMode(names);
    for(int i=0;i<2;i++) {
      nt.getTable(names.get(0)).getEntry("rawfiducials").setDoubleArray(new double[]{14,i*.01,0,1,3,3,0});
      nt.getTable(names.get(2)).getEntry("rawfiducials").setDoubleArray(new double[]{10,i*.01,0,1,3,3,0});
      nt.flush();Thread.sleep(5);
      mode.update(true,true,true);
      if(i==0) Thread.sleep(120);
    }
    assertEquals(HubTagMode.Mode.HUB_TAGS,mode.mode());
    assertEquals(2,mode.leader(),"the only camera seeing a red hub tag leads");
    assertArrayEquals(HubTagMode.toArray(HubTagMode.RED_HUB_TAGS),
        nt.getTable(names.get(2)).getEntry("fiducial_id_filters_set").getDoubleArray(new double[0]));
    for(String other:names.subList(0,2))
      assertArrayEquals(HubTagMode.NO_TAGS,
          nt.getTable(other).getEntry("fiducial_id_filters_set").getDoubleArray(new double[0]));
    mode.update(true,false,true);
    for(String any:names)
      assertArrayEquals(HubTagMode.ALL_TAGS,
          nt.getTable(any).getEntry("fiducial_id_filters_set").getDoubleArray(new double[0]),
          "the pit switch returns every camera to all tags");
  }

  @Test
  void frameFreshnessUsesNanosecondsAndRejectsMissingFutureAndOldRecords() {
    long now = 2_000_000_000L;
    assertTrue(HubTagMode.freshFrame(now, now));
    assertTrue(HubTagMode.freshFrame(now, now - 250_000_000L));
    assertFalse(HubTagMode.freshFrame(now, now - 250_000_001L));
    assertFalse(HubTagMode.freshFrame(now, now + 1));
    assertFalse(HubTagMode.freshFrame(now, 0));
  }

  @Test
  void lostLeaderIsHeldThenSearchesOnHubTagsBeforeAllTagsReturn() throws Exception {
    assertTrue(org.wpilib.hardware.hal.HAL.initialize());
    org.wpilib.simulation.SimHooks.resumeTiming();
    var nt = org.wpilib.networktables.NetworkTableInstance.getDefault();
    String camera = "limelight-test-hub-dropout";
    var table = nt.getTable(camera);
    var mode = new HubTagMode(java.util.List.of(camera));
    try (var publisher = table.getDoubleArrayTopic("rawfiducials").publish();
         var subscriber = table.getDoubleArrayTopic("rawfiducials").subscribe(new double[0])) {
      publisher.set(new double[] {20, 0, 0, 1, 3, 3, 0});
      nt.flush();
      Thread.sleep(5);
      mode.update(true, true, false);
      Thread.sleep(120);
      // The next real frame keeps visibility continuous across the normal rising debounce.
      publisher.set(new double[] {20, .01, 0, 1, 3, 3, 0});
      nt.flush();
      Thread.sleep(5);
      mode.update(true, true, false);
      assertEquals(HubTagMode.Mode.HUB_TAGS, mode.mode());
      assertArrayEquals(HubTagMode.toArray(HubTagMode.BLUE_HUB_TAGS),
          table.getEntry("fiducial_id_filters_set").getDoubleArray(new double[0]));
      long retainedTimestamp = subscriber.getAtomic().timestamp;
      // A single dropped frame keeps the leader.
      Thread.sleep(150);
      mode.update(true, true, false);
      assertEquals(HubTagMode.Mode.HUB_TAGS, mode.mode(), "0.15 s without a hub tag is held");
      // Past the hold (the last frame stays fresh for 0.25 s), every camera searches on hub tags:
      // no other field tag can mix in yet.
      Thread.sleep(400);
      mode.update(true, true, false);
      assertEquals(HubTagMode.Mode.HUB_SEARCH, mode.mode(), "0.55 s after the last frame searches");
      assertArrayEquals(HubTagMode.toArray(HubTagMode.BLUE_HUB_TAGS),
          table.getEntry("fiducial_id_filters_set").getDoubleArray(new double[0]));
      // A dropped camera leaves its last nonempty array in NT; it must not keep selecting hub tags.
      Thread.sleep(1000);
      mode.update(true, true, false);
      assertEquals(retainedTimestamp, subscriber.getAtomic().timestamp);
      assertEquals(20, subscriber.getAtomic().value[0]);
      assertEquals(HubTagMode.Mode.WAITING_FOR_HUB_TAGS, mode.mode());
      assertArrayEquals(HubTagMode.ALL_TAGS,
          table.getEntry("fiducial_id_filters_set").getDoubleArray(new double[0]));
      assertFalse(nt.getEntry("/Catalyst/Numbers/Vision/SeeingHubTag").getBoolean(true));
      assertEquals(0, nt.getEntry("/Catalyst/Numbers/Vision/VisibleRawHubTagCount").getDouble(-1));
    }
  }

  @Test void aLostLeaderHandsOverThroughHubSearchWithoutReturningToAllTags() throws Exception {
    assertTrue(org.wpilib.hardware.hal.HAL.initialize());
    org.wpilib.simulation.SimHooks.resumeTiming();
    var nt=org.wpilib.networktables.NetworkTableInstance.getDefault();
    var names=java.util.List.of("limelight-test-rear-handover","limelight-test-left-handover","limelight-test-right-handover");
    var tables=names.stream().map(nt::getTable).toList();
    var mode=new HubTagMode(names);
    for(int i=0;i<2;i++) {
      tables.get(0).getEntry("rawfiducials").setDoubleArray(new double[]{25,i*.01,0,1,3,3,0});
      nt.flush();Thread.sleep(5);
      mode.update(true,true,false);
      if(i==0) Thread.sleep(120);
    }
    assertEquals(0,mode.leader(),"the shooter camera leads");
    // The robot turns: the shooter camera loses the hub; the paused cameras report nothing.
    Thread.sleep(350);
    mode.update(true,true,false);
    assertEquals(HubTagMode.Mode.HUB_SEARCH,mode.mode());
    for(var table:tables)
      assertArrayEquals(HubTagMode.toArray(HubTagMode.BLUE_HUB_TAGS),
          table.getEntry("fiducial_id_filters_set").getDoubleArray(new double[0]),
          "every camera searches on hub tags, never all field tags, during a handover");
    // The right camera, now searching on hub tags, finds one and takes the lead.
    for(int i=0;i<2;i++) {
      tables.get(2).getEntry("rawfiducials").setDoubleArray(new double[]{20,i*.01,0,1,3,3,0});
      nt.flush();Thread.sleep(5);
      mode.update(true,true,false);
      if(i==0) Thread.sleep(120);
    }
    assertEquals(HubTagMode.Mode.HUB_TAGS,mode.mode());
    assertEquals(2,mode.leader());
    for(int other:new int[]{0,1})
      assertArrayEquals(HubTagMode.NO_TAGS,
          tables.get(other).getEntry("fiducial_id_filters_set").getDoubleArray(new double[0]));
  }

  @Test
  void bothVisibleHubIdsRemainEligibleRegardlessOfPrimaryOrderAndDuplicates() {
    double[] first = {20, 0, 0, 1, 3, 3, 0, 21, 0, 0, 1, 3, 3, 0};
    double[] swapped = {21, 0, 0, 1, 3, 3, 0, 20, 0, 0, 1, 3, 3, 0,
        21, 0, 0, 1, 3, 3, 0, Double.NaN, 0, 0, 1, 3, 3, 0, 25, 0};
    assertArrayEquals(new double[] {20, 21}, HubTagMode.visibleHubIds(first, HubTagMode.BLUE_HUB_TAGS));
    assertArrayEquals(new double[] {20, 21}, HubTagMode.visibleHubIds(swapped, HubTagMode.BLUE_HUB_TAGS));
    assertArrayEquals(new double[0], HubTagMode.visibleHubIds(first, HubTagMode.RED_HUB_TAGS));
    assertEquals(8, HubTagMode.toArray(HubTagMode.BLUE_HUB_TAGS).length);
    assertEquals(8, HubTagMode.toArray(HubTagMode.RED_HUB_TAGS).length);
  }

  @Test
  void hubTagsOnlyOnceAHubTagIsInView() {
    assertEquals(HubTagMode.Mode.ALL_TAGS, HubTagMode.next(false, true));
    assertEquals(HubTagMode.Mode.WAITING_FOR_HUB_TAGS, HubTagMode.next(true, false));
    assertEquals(HubTagMode.Mode.HUB_TAGS, HubTagMode.next(true, true));
  }

  @Test
  void rawFiducialsAreReadSevenNumbersATag() {
    // Two tags: 14 (not a hub tag) then 25 (blue hub).
    double[] raw = {14, 0.1, 0.2, 0.3, 2.5, 2.6, 0.01, 25, 0.1, 0.2, 0.3, 2.5, 2.6, 0.01};
    assertTrue(HubTagMode.seesAny(raw, HubTagMode.BLUE_HUB_TAGS));
    assertFalse(HubTagMode.seesAny(raw, HubTagMode.RED_HUB_TAGS));
    assertFalse(HubTagMode.seesAny(new double[] {25, 0.1}, HubTagMode.BLUE_HUB_TAGS), "a torn array");
    assertFalse(HubTagMode.seesAny(new double[0], HubTagMode.BLUE_HUB_TAGS));
  }

  @Test
  void theHubSetsAre581sAndSorted() {
    assertArrayEquals(new double[] {2, 3, 4, 5, 8, 9, 10, 11}, HubTagMode.toArray(HubTagMode.RED_HUB_TAGS));
    assertArrayEquals(new double[] {18, 19, 20, 21, 24, 25, 26, 27}, HubTagMode.toArray(HubTagMode.BLUE_HUB_TAGS));
    assertEquals(32, HubTagMode.ALL_TAGS.length);
  }

  @Test
  void steadinessIs581sTenLoopAverageUnderAThirdOfAG() {
    ShotSteadiness s = new ShotSteadiness();
    assertTrue(s.steady(ShotSteadiness.DEFAULT_THRESHOLD_MPS2), "no reading: never blocks a shot");
    for (int i = 0; i < 10; i++) {
      s.add(1.2, 0.0); // a Pigeon at rest reads about this much (Catalyst X1)
    }
    assertTrue(s.steady(ShotSteadiness.DEFAULT_THRESHOLD_MPS2));
    // One hard hit is averaged over ten loops: 1.2 x 9/10 + 25/10 = 3.58 m/s^2 > 3.43.
    s.add(25.0, 0.0);
    assertFalse(s.steady(ShotSteadiness.DEFAULT_THRESHOLD_MPS2));
    for (int i = 0; i < 10; i++) {
      s.add(0.5, 0.5);
    }
    assertTrue(s.steady(ShotSteadiness.DEFAULT_THRESHOLD_MPS2), "the hit has left the window");
    s.add(Double.NaN, 0.0);
    assertEquals(Math.hypot(0.5, 0.5), s.magnitude(), 1e-9, "a missing reading changes nothing");
  }
}
