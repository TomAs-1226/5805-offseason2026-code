package frc.robot.config;

import edu.wpi.first.wpilibj.RobotController;

/**
 * Which physical robot this code is running on, resolved from the roboRIO's serial number.
 *
 * <p>TODO(5805): the serial below is 581's practice roboRIO, carried over from their source. It
 * will never match ours, so {@link #IS_COMP_BOT} is currently always true. Replace it with our own
 * roboRIO serial (Driver Station reports it, or {@code RobotController.getSerialNumber()}) once we
 * know whether we are running more than one robot. If 5805 only ever has one robot this whole enum
 * can go away — but several ported behaviors branch on it, so it stays until those land.
 */
public enum RobotKind {
  PRACTICE_BOT,
  COMP_BOT;

  public static final boolean IS_COMP_BOT = fromSerialNumber() == COMP_BOT;

  /** Returns the RobotKind by matching the serial number to a known RobotKind. */
  public static RobotKind fromSerialNumber() {
    return switch (RobotController.getSerialNumber()) {
      case "0322443D" -> PRACTICE_BOT;
      default -> COMP_BOT;
    };
  }

  RobotKind() {}
}
