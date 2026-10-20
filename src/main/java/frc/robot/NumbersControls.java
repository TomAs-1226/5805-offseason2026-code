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
    c.add(Control.driver("Left stick", "Drive, field-centric; circular center deadband preserves every diagonal"));
    c.add(Control.driver("Right stick", "Turn. LIGHT/FULL hold heading while driving; VETERAN starts with assists OFF. Shooting aim still turns while held"));
    c.add(Control.driver("RT", "Hub scoring only while held; immediate pre-spin. Waits only for reliable FMS shifts, otherwise timing allows shooting. Release stops"));
    c.add(Control.driver("Y", "Shuttle while held: previous targets with live distance/aim when usable; otherwise stationary driver-aimed 8.71 m preset. Release stops"));
    c.add(Control.driver("LT", "Intake while held. The intake stays out when let go"));
    c.add(new Control("LT + right-stick click", "Extra reach +0.10 inch for this deployment; release the click and keep intaking", "Driver", true));
    c.add(new Control("LT + left-stick click", "Extra reach +0.20 inch for this deployment; D-pad up/retract resets it", "Driver", true));
    c.add(Control.driver("LB", "Intake and face while held: intake, and the intake end turns to wherever "
        + "the left stick points, the robot turning about the intake"));
    c.add(Control.driver("RB", "Boosted intake while held; translation, strafe and rotation at 70% normal. Release restores normal"));
    c.add(Control.driver("A", "Defend toggle: intake in, shooter including idle off, full drive speed/current and direct response; cameras stay on"));
    c.add(Control.driver("B", "Unjam: one tap runs it for about a second"));
    c.add(Control.driver("X", "X-brake while held"));
    c.add(Control.driver("View", "Forward is where the robot faces now (reset heading)"));
    c.add(Control.driver("D-pad up", "Retract the intake. It stays in until an intake button brings it out"));
    c.add(Control.driver("D-pad left", "Eject while held"));
    c.add(Control.driver("D-pad right", "Fixed 1.42 m close force shot while held, manually aimed; still waits for shooter and hood readiness"));
    return c;
  }

  /** The controls manifest as the Console reads it. */
  static String manifest() {
    return ConsoleManifest.controls(bindings());
  }
}
