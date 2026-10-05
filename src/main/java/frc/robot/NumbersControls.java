package frc.robot;

import frc.robot.ConsoleManifest.Control;
import java.util.ArrayList;
import java.util.List;

/**
 * What Numbers' buttons do, for Catalyst Console's controls manifest ({@code
 * /Catalyst/Controls/.manifest}) - read off {@link Numbers#bindControls} and {@link
 * Numbers#teleopDrive}, named the way a driver says them on the PS5 DualSense both pads are. Keep the two in
 * step: a binding changed there and not here is a Console that lies to a new driver.
 *
 * <p>The driver's pad is kept to what a new driver needs - drive, turn, shoot, intake, eject - and
 * everything that can hurt a match (the force shot, reset heading) is the operator's.
 */
final class NumbersControls {
  private NumbersControls() {}

  /** Every binding of the Drive mode, the driver's first, sticks then buttons. */
  static List<Control> bindings() {
    List<Control> c = new ArrayList<>();
    c.add(Control.driver("Left stick", "Drive, field-centric"));
    c.add(Control.driver("Right stick", "Turn. At rest, the robot holds its heading; the aim turns it while it shoots"));
    c.add(Control.driver("L1", "Shoot while held: score in our zone, feed anywhere else. Let go and it stops"));
    c.add(Control.driver("R1", "Intake while held"));
    c.add(Control.driver("Circle", "Eject while held"));
    c.add(Control.driver("Cross", "Stop shooting or feeding, even with L1 down; press L1 again to shoot"));
    c.add(Control.driver("Square", "X-brake while held"));
    c.add(Control.driver("R2", "Overdrive while held, if the Driver Station delivers R2"));
    // Built and on no button: the driver chooses where it goes (Numbers.holdIntakeFacing).
    c.add(Control.driver("Not assigned", "Intake and face: intake while held, and the intake end turns to "
        + "wherever the left stick points, the robot turning about the intake"));
    c.add(Control.operator("Options", "Take the drive / give it back (both pads buzz)"));
    c.add(Control.operator("Create", "Driver speed limit: 100%, 70%, 45% (1, 2, 3 buzzes)"));
    c.add(Control.operator("Cross", "We won auto (when the field has not said)"));
    c.add(Control.operator("Circle", "We lost auto (when the field has not said)"));
    c.add(Control.operator("D-pad up", "Forward is where the robot faces now (reset heading)"));
    c.add(Control.operator("D-pad left", "Less help: assist level down (FULL, LIGHT, OFF)"));
    c.add(Control.operator("D-pad right", "More help: assist level up (OFF, LIGHT, FULL)"));
    c.add(Control.operator("Right stick", "Nudge the heading while the driver drives"));
    c.add(Control.operator("R1", "Force a shot while held, bypassing every interlock"));
    c.add(Control.operator("Triangle", "Unjam while held"));
    c.add(Control.operator("Square", "Home the hood and the deploy"));
    c.add(Control.operator("L1", "Intake gets the current while held"));
    return c;
  }

  /** The controls manifest as the Console reads it. */
  static String manifest() {
    return ConsoleManifest.controls(bindings());
  }
}
