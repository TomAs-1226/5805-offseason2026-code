package frc.robot.drive;

/**
 * How much the shared control helps, on the operator's D-pad.
 *
 * <ul>
 *   <li>{@link #OFF}: the driver's sticks, untouched. (The aim still turns the robot while it shoots:
 *       that is the shot, not an assist, and has its own switch, Aim/Turns.)
 *   <li>{@link #LIGHT}: the heading hold and the acceleration limit - help that needs no pose and
 *       cannot be wrong about the field.
 *   <li>{@link #FULL}: also the bump snap and the trench centring, which act on where the robot
 *       believes it is.
 * </ul>
 */
public enum AssistLevel {
  OFF,
  LIGHT,
  FULL;

  /** One step up, stopping at FULL. */
  public AssistLevel up() {
    return values()[Math.min(ordinal() + 1, values().length - 1)];
  }

  /** One step down, stopping at OFF. */
  public AssistLevel down() {
    return values()[Math.max(ordinal() - 1, 0)];
  }

  /** The heading hold and the acceleration limit apply. */
  public boolean smooths() {
    return this != OFF;
  }

  /** The field assists (bump, trench) apply. */
  public boolean usesField() {
    return this == FULL;
  }
}
