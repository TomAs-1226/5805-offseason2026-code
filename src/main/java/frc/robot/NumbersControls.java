package frc.robot;

import frc.robot.ConsoleManifest.Control;
import java.util.ArrayList;
import java.util.List;

/**
 * What Numbers' buttons do, for Catalyst Console's controls manifest ({@code
 * /Catalyst/Controls/.manifest}) - read off {@link Numbers#bindControls} and {@link
 * Numbers#teleopDrive}, named the way the driver names them on their Xbox-style pad. Keep the two in
 * step: a binding changed there and not here is a Console that lies to the driver.
 *
 * <p>One driver, one pad, no operator. The map is the driver's own (2026-10-04). Every shot and
 * every intake runs while its button is down and stops when it is let go. The two taps are the
 * heading reset and the unjam, which runs for a short time and stops by itself.
 */
final class NumbersControls {
  private NumbersControls() {}

  /** Every binding of the Drive mode: sticks, then the triggers and bumpers, then the buttons. */
  static List<Control> bindings() {
    List<Control> c = new ArrayList<>();
    c.add(Control.driver("Left stick", "Drive, field-centric"));
    c.add(Control.driver("Right stick", "Turn. LIGHT/FULL hold heading while driving; VETERAN starts with assists OFF. Shooting aim still turns while held"));
    c.add(Control.driver("RT", "Shoot while held: scores in our zone, feeds toward it from anywhere else. Let go and it stops"));
    c.add(Control.driver("Y", "Shuttle toward our zone while held; never switches to hub scoring. Needs a usable pose"));
    c.add(Control.driver("LT", "Intake while held. The intake stays out when let go"));
    c.add(new Control("LT + right-stick click", "Extra reach +0.10 inch for this deployment; release the click and keep intaking", "Driver", true));
    c.add(new Control("LT + left-stick click", "Extra reach +0.20 inch for this deployment; D-pad up/retract resets it", "Driver", true));
    c.add(Control.driver("LB", "Intake and face while held: intake, and the intake end turns to wherever "
        + "the left stick points, the robot turning about the intake"));
    c.add(Control.driver("RB", "Overdrive while held: more drive current, same top speed. With an intake "
        + "button down it gives the intake the battery current instead"));
    c.add(Control.driver("A", "Defend mode, on and off: intake in, every mechanism off, the drive gets the battery"));
    c.add(Control.driver("B", "Unjam: one tap runs it for about a second"));
    c.add(Control.driver("X", "X-brake while held"));
    c.add(Control.driver("View", "Forward is where the robot faces now (reset heading)"));
    c.add(Control.driver("D-pad up", "Retract the intake. It stays in until an intake button brings it out"));
    c.add(Control.driver("D-pad left", "Eject while held"));
    c.add(Control.driver("D-pad right", "Force a shot while held, bypassing every interlock"));
    return c;
  }

  /** The controls manifest as the Console reads it. */
  static String manifest() {
    return ConsoleManifest.controls(bindings());
  }
}
