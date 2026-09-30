package frc.robot;

import frc.robot.ConsoleManifest.Control;
import java.util.ArrayList;
import java.util.List;

/**
 * What Numbers' buttons do, for Catalyst Console's controls manifest ({@code
 * /Catalyst/Controls/.manifest}) - read off {@link Numbers#bindControls} and {@link
 * Numbers#teleopDrive}, named the way a driver says them on an Xbox-layout pad. Keep the two in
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
    c.add(Control.driver("Right stick", "Turn (the aim turns the robot while it shoots)"));
    c.add(Control.driver("Left trigger", "Shoot: score in our zone, feed anywhere else"));
    c.add(Control.driver("Right trigger", "Intake while held"));
    c.add(Control.driver("Left bumper", "Eject while held"));
    c.add(Control.driver("B", "Stop shooting or feeding"));
    c.add(Control.driver("X", "X-brake while held"));
    c.add(Control.driver("Right bumper", "Overdrive while held: full speed, the drive gets the current"));
    c.add(Control.operator("Start", "Take the drive / give it back (both pads buzz)"));
    c.add(Control.operator("Back", "Driver speed limit: 100%, 70%, 45% (1, 2, 3 buzzes)"));
    c.add(Control.operator("A", "We won auto (when the field has not said)"));
    c.add(Control.operator("B", "We lost auto (when the field has not said)"));
    c.add(Control.operator("D-pad up", "Forward is where the robot faces now (reset heading)"));
    c.add(Control.operator("Right bumper", "Force a shot, bypassing every interlock"));
    c.add(Control.operator("Y", "Unjam"));
    c.add(Control.operator("X", "Home the hood and the deploy"));
    c.add(Control.operator("Left bumper", "Intake gets the current while held"));
    return c;
  }

  /** The controls manifest as the Console reads it. */
  static String manifest() {
    return ConsoleManifest.controls(bindings());
  }
}
