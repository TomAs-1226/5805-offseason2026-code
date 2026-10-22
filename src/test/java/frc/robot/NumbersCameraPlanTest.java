package frc.robot;

import static org.junit.jupiter.api.Assertions.*;
import java.util.HashSet;
import org.junit.jupiter.api.Test;

class NumbersCameraPlanTest {
  @Test void eachInstalledCameraHasUniqueIdentityAndAddressWithRearPreserved() {
    assertEquals(3,Constants.Vision.ALL.size());
    assertEquals(3,new HashSet<>(Constants.Vision.ALL.stream().map(Constants.Vision.Camera::name).toList()).size());
    assertEquals(3,new HashSet<>(Constants.Vision.ALL.stream().map(Constants.Vision.Camera::address).toList()).size());
    assertEquals("10.58.5.13",Constants.Vision.SHOOTER.address());
    assertEquals("http://10.58.5.13:5800/",Constants.Vision.SHOOTER.streamUrl());
    assertEquals(java.util.Set.of("rear","left","right"),
        new HashSet<>(Constants.Vision.ALL.stream().map(Constants.Vision.Camera::role).toList()));
    assertEquals(java.util.Set.of("http://10.58.5.13:5800/","http://10.58.5.12:5800/","http://10.58.5.11:5800/"),
        new HashSet<>(Constants.Vision.ALL.stream().map(Constants.Vision.Camera::streamUrl).toList()));
  }
  @Test void sideMountsRetainConfirmed581GeometryWithCanonicalNwuSigns() {
    var left=Constants.Vision.LEFT.mount(); var right=Constants.Vision.RIGHT.mount();
    assertEquals(-7.5115*.0254,left.getX(),1e-9);
    assertEquals(13.9087*.0254,left.getY(),1e-9);
    assertEquals(-13.9087*.0254,right.getY(),1e-9);
    assertEquals(Math.toRadians(-15),left.getRotation().getY(),1e-9);
    assertEquals(Math.PI/2,left.getRotation().getZ(),1e-9);
    assertEquals(-Math.PI/2,right.getRotation().getZ(),1e-9);
    assertTrue(Constants.isPlaceholder("Vision.LEFT"));
    assertTrue(Constants.isPlaceholder("Vision.RIGHT"));
  }
}
