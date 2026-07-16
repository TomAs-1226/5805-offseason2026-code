package frc.robot;

/**
 * Every CAN ID, bus name, DIO port, and controller port on the robot.
 *
 * <p>This is the single edit point for hardware. If 5805's offseason robot is a true physical clone
 * of 581's comp bot the IDs carry over unchanged; if anything was wired differently, change it here
 * and nowhere else.
 *
 * <p>The IDs below are transcribed from 581's {@code Hardware.java}. The swerve IDs are duplicated
 * from {@code TunerConstants} rather than referenced, because that file is Tuner X-generated and
 * gets replaced wholesale — they are listed here for documentation only. {@link
 * frc.robot.generated.TunerConstants} remains the source of truth for swerve.
 */
public final class Constants {
  private Constants() {}

  /**
   * The CANivore's name, as set on the device itself in Tuner X.
   *
   * <p>581 calls theirs "581CANivore". This must match whatever 5805's CANivore is actually named
   * or every device on the bus fails to construct.
   */
  public static final String CANIVORE_BUS_NAME = "5805CANivore";

  /** Devices on the roboRIO's own CAN bus rather than the CANivore. */
  public static final class Rio {
    private Rio() {}

    public static final int INTAKE_LEFT_MOTOR = 16;
    public static final int INTAKE_RIGHT_MOTOR = 17;
  }

  /** Devices on the CANivore. */
  public static final class Canivore {
    private Canivore() {}

    public static final int PIGEON = 2;

    // Swerve — documentation only; TunerConstants owns these.
    public static final int FRONT_LEFT_DRIVE_MOTOR = 3;
    public static final int FRONT_LEFT_STEER_MOTOR = 4;
    public static final int FRONT_LEFT_ENCODER = 11;
    public static final int FRONT_RIGHT_DRIVE_MOTOR = 5;
    public static final int FRONT_RIGHT_STEER_MOTOR = 6;
    public static final int FRONT_RIGHT_ENCODER = 12;
    public static final int BACK_LEFT_DRIVE_MOTOR = 7;
    public static final int BACK_LEFT_STEER_MOTOR = 8;
    public static final int BACK_LEFT_ENCODER = 13;
    public static final int BACK_RIGHT_DRIVE_MOTOR = 9;
    public static final int BACK_RIGHT_STEER_MOTOR = 10;
    public static final int BACK_RIGHT_ENCODER = 14;

    /** Deploy is a CTRE DifferentialMechanism: 15 leads, 30 follows, mounted opposed. */
    public static final int DEPLOY_LEADER_MOTOR = 15;

    public static final int DEPLOY_FOLLOWER_MOTOR = 30;

    public static final int CONVEYOR_TOP_MOTOR = 18;
    public static final int CONVEYOR_BOTTOM_MOTOR = 19;

    public static final int FEEDER_TOP_MOTOR = 20;
    public static final int FEEDER_BOTTOM_MOTOR = 21;

    public static final int SHOOTER_HOOD_MOTOR = 22;

    // Shooter: four motors, but only TOP_RIGHT is ever commanded — the other three are
    // Phoenix Followers of it. 581's source comments claim top-left leads; it does not.
    public static final int SHOOTER_BOTTOM_LEFT_MOTOR = 23;
    public static final int SHOOTER_BOTTOM_RIGHT_MOTOR = 24;
    public static final int SHOOTER_TOP_LEFT_MOTOR = 25;
    public static final int SHOOTER_TOP_RIGHT_MOTOR = 26;
  }

  /**
   * The hopper CANrange. 581 puts this on the roboRIO bus for the comp bot and the CANivore for the
   * practice bot; pick one and wire it consistently.
   */
  public static final int HOPPER_CANRANGE = 27;

  /** roboRIO DIO ports. */
  public static final class Dio {
    private Dio() {}

    public static final int TOWER_SENSOR = 9;
  }

  /** Driver station USB ports. */
  public static final class Controllers {
    private Controllers() {}

    public static final int DRIVER = 0;
    public static final int OPERATOR = 1;
  }
}
