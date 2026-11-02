package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.catalyst.hardware.CANRegistry;
import frc.lib.catalyst.hardware.CatalystCANBus;
import frc.robot.Constants.CanDevice;
import java.util.HashMap;
import java.util.Map;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Transform3d;

/** The wiring plan, checked without a robot: ids, buses, and the numbers derived from the plan. */
class CanPlanTest {

  @Test
  void phoenixPigeonMountMatchesTheConfirmedForwardFacingXArrow() {
    var mount = TunerConstants.DrivetrainConstants.Pigeon2Configs.MountPose;
    assertEquals(0.0, mount.MountPoseYaw, 1e-9,
        "Numbers' X arrow points forward; the inherited 581 minus-90 mount rotates acceleration");
    assertEquals(0.0, mount.MountPosePitch, 1e-9);
    assertEquals(0.0, mount.MountPoseRoll, 1e-9);
  }

  @Test
  void noTwoDevicesShareAnIdOnOneBus() {
    Map<String, CanDevice> seen = new HashMap<>();
    for (CanDevice d : Constants.canPlan()) {
      assertTrue(d.id() >= 0 && d.id() <= 62, d + ": CAN ids run 0 to 62");
      // Normalised the way CANRegistry normalises: "2", "can_s2" and a CANivore's name each mean one
      // bus, and a raw-string key would alias two spellings of one wire apart.
      String key = CatalystCANBus.of(d.bus()).name() + "/" + d.id();
      CanDevice other = seen.put(key, d);
      assertTrue(other == null, d.name() + " and " + (other == null ? "" : other.name()) + " both claim " + key);
    }
  }

  @Test
  void theDrivetrainKeepsABusToItselfAndTheMechanismsAreSplitAcrossTheRest() {
    // Phoenix swerve needs every module and the Pigeon on one bus, and nothing else may join them:
    // that bus carries odometry, and it is the only one with an SPI controller to itself.
    for (CanDevice d : Constants.canPlan()) {
      boolean drivetrain = d.name().startsWith("Front") || d.name().startsWith("Back") || d.name().equals("Pigeon");
      assertEquals(drivetrain, Constants.DRIVETRAIN_BUS.equals(d.bus()),
          d.name() + " is on " + d.bus());
    }
    // Intake rollers and extension gearboxes use separate physical Systemcore ports.
    assertEquals("can_s4", Constants.INTAKE_BUS);
    assertEquals("can_s3", Constants.EXTENDER_BUS);
    assertEquals(31, Constants.Mechanisms.INTAKE_RIGHT);
    assertEquals(50, Constants.Mechanisms.INTAKE_LEFT);
    assertEquals(java.util.Set.of("can_s0", "can_s1", "can_s2", "can_s3", "can_s4"),
        new java.util.HashSet<>(Constants.allBuses()));
    assertEquals(Constants.allBuses().size(), new java.util.HashSet<>(Constants.allBuses()).size(), "no bus listed twice");
  }

  @Test
  void eachMechanismGroupIsOnTheBusThePlanGivesIt() {
    java.util.Map<String, String> want = java.util.Map.ofEntries(
        java.util.Map.entry("DeployLeader", Constants.EXTENDER_BUS),
        java.util.Map.entry("DeployFollower", Constants.EXTENDER_BUS),
        java.util.Map.entry("IntakeLeft", Constants.INTAKE_BUS),
        java.util.Map.entry("IntakeRight", Constants.INTAKE_BUS),
        java.util.Map.entry("ConveyorTop", Constants.SHOOTER_BUS),
        java.util.Map.entry("ConveyorBottom", Constants.SHOOTER_BUS),
        java.util.Map.entry("FeederTop", Constants.SHOOTER_BUS),
        java.util.Map.entry("FeederBottom", Constants.SHOOTER_BUS),
        java.util.Map.entry("Hood", Constants.SENSOR_BUS),
        java.util.Map.entry("ShooterBottomLeft", Constants.SHOOTER_BUS),
        java.util.Map.entry("ShooterBottomRight", Constants.SHOOTER_BUS),
        java.util.Map.entry("ShooterTopLeft", Constants.SHOOTER_BUS),
        java.util.Map.entry("ShooterTopRight", Constants.SHOOTER_BUS),
        java.util.Map.entry("HopperCANrange", Constants.SENSOR_BUS));
    for (CanDevice d : Constants.canPlan()) {
      String bus = want.get(d.name());
      if (bus != null) {
        assertEquals(bus, d.bus(), d.name());
      }
    }
  }

  @Test
  void theRegistryRefusesASecondDeviceOnAClaimedId() {
    CANRegistry.clear();
    try {
      CANRegistry.register("FrontLeftDrive", 3, "5805CANivore", "TalonFX");
      // The same device claiming again is fine; a different one on the same wire is a boot-time
      // exception naming both, which is how a wrong plan should fail.
      CANRegistry.register("FrontLeftDrive", 3, "5805CANivore", "TalonFX");
      assertThrows(CANRegistry.CANConflictException.class,
          () -> CANRegistry.register("Hood", 3, "5805CANivore", "TalonFX"));
      // One id on two buses is two devices.
      CANRegistry.register("Hood", 3, "can_s2", "TalonFX");
    } finally {
      CANRegistry.clear();
    }
  }

  @Test
  void theSpeedAtTwelveVoltsFollowsTheRatioAndTheWheel() {
    // 581's X1 set, 10T pinion, a 2 in radius: 5800 rpm / 60 / 7.6737 * 2 pi * 0.0508 m = 4.02 m/s -
    // exactly the speed 581's comp bot file carries, which is how that default was chosen.
    double expected = TunerConstants.KRAKEN_X60_FOC_FREE_RPM / 60.0
        / TunerConstants.FrontLeft.DriveMotorGearRatio * 2 * Math.PI * TunerConstants.FrontLeft.WheelRadius;
    assertEquals(expected, TunerConstants.kSpeedAt12Volts.in(org.wpilib.units.Units.MetersPerSecond), 1e-9);
    if (Constants.isPlaceholder("TunerConstants.DRIVE_GEAR_RATIO")
        && Constants.isPlaceholder("TunerConstants.WHEEL_RADIUS_IN")) {
      assertEquals(4.02, TunerConstants.kSpeedAt12Volts.in(org.wpilib.units.Units.MetersPerSecond), 0.005);
      assertEquals(5.4, TunerConstants.FrontLeft.CouplingGearRatio, 1e-12);
    }
  }

  @Test
  void the581CameraMountsBecomeNwu() {
    // 581's left camera: 13.9 in to the LEFT (their right = -13.9), facing left, tilted UP 15 deg.
    Transform3d left = Constants.Vision.from581(-7.5115, -13.9087, 16.5995, 15.0, 90.0, 0.0);
    assertEquals(-7.5115 * 0.0254, left.getX(), 1e-12);
    assertEquals(13.9087 * 0.0254, left.getY(), 1e-12, "NWU: left is +Y");
    assertEquals(16.5995 * 0.0254, left.getZ(), 1e-12);
    assertEquals(-15.0, Math.toDegrees(left.getRotation().getY()), 1e-9, "NWU: nose up is a negative pitch");
    assertEquals(90.0, Math.toDegrees(left.getRotation().getZ()), 1e-9);

    // The shooter camera looks backward and up; its optical axis must point back, up and not sideways.
    Transform3d shooter = Constants.Vision.SHOOTER.mount();
    var axis = new org.wpilib.math.geometry.Translation3d(1, 0, 0).rotateBy(shooter.getRotation());
    assertTrue(axis.getX() < -0.9, "faces backward: " + axis);
    assertTrue(axis.getZ() > 0.3, "tilted up toward the hub: " + axis);
    assertEquals(0.0, axis.getY(), 1e-9);
  }
}
