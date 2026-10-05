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
    c.add(Control.driver("Right stick", "Turn. At rest, the robot holds its heading; the aim turns it while it shoots"));
    c.add(Control.driver("RT", "Shoot at the hub while held. Let go and it stops. Outside our zone it waits"));
    c.add(Control.driver("LT", "Intake while held"));
    c.add(Control.driver("LB", "Intake and face while held: intake, and the intake end turns to wherever "
        + "the left stick points, the robot turning about the intake"));
    c.add(Control.driver("RB", "Overdrive while held: more drive current, same top speed"));
    c.add(Control.driver("Y", "Shuttle toward our zone while held, from anywhere"));
    c.add(Control.driver("A", "Eject while held"));
    c.add(Control.driver("B", "Unjam: one tap runs it for about a second (the back-right paddle)"));
    c.add(Control.driver("X", "X-brake while held (the back-left paddle)"));
    c.add(Control.driver("View", "Forward is where the robot faces now (reset heading)"));
    c.add(Control.driver("D-pad right", "Force a shot while held, bypassing every interlock (the small right bumper)"));
    c.add(Control.driver("D-pad left", "Intake overdrive while held: intake, with the battery current the "
        + "other mechanisms give up (the small left bumper)"));
    return c;
  }

  /** The controls manifest as the Console reads it. */
  static String manifest() {
    return ConsoleManifest.controls(bindings());
  }
}
