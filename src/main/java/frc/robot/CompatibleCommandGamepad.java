package frc.robot;

import java.util.Locale;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.driverstation.GenericHID;
import org.wpilib.driverstation.NiDsPS5Controller;
import org.wpilib.driverstation.NiDsXboxController;
import org.wpilib.event.EventLoop;

/** Keeps the driver's physical controls identical across NI and 2027 SDL layouts. */
final class CompatibleCommandGamepad extends CommandGamepad {
  private final MappedGamepad mapped;

  CompatibleCommandGamepad(int port) {
    this(new MappedGamepad(port));
  }

  private CompatibleCommandGamepad(MappedGamepad gamepad) {
    super(gamepad);
    mapped = gamepad;
  }

  // CommandGamepad's named button factories otherwise bypass Gamepad.getButton() and read raw SDL
  // indices. Route ALL of them through the same mapping used by direct level reads.
  @Override
  public Trigger button(int button, EventLoop loop) {
    if (!DriverStationCompatibility.isNi()) return super.button(button, loop);
    // Each teleop enable gets fresh parent-scoped triggers. Do not cache them across enables:
    // command3 permanently unbinds a trigger when its creation scope (the old teleop) expires.
    return new Trigger(Scheduler.getDefault(), loop, () -> mapped.logicalButton(button));
  }

  @Override
  public Trigger button(int button) {
    return button(button, Scheduler.getDefault().getDefaultEventLoop());
  }

  @Override
  public Trigger leftTrigger(double threshold, EventLoop loop) {
    if (!DriverStationCompatibility.isNi()) return super.leftTrigger(threshold, loop);
    return new Trigger(Scheduler.getDefault(), loop, () -> getLeftTrigger() > threshold);
  }

  @Override
  public Trigger rightTrigger(double threshold, EventLoop loop) {
    if (!DriverStationCompatibility.isNi()) return super.rightTrigger(threshold, loop);
    return new Trigger(Scheduler.getDefault(), loop, () -> getRightTrigger() > threshold);
  }

  String layout() {
    if (!DriverStationCompatibility.isNi()) return "FIRST_2027_SDL";
    return mapped.playStation() ? "NI_PLAYSTATION" : "NI_XBOX";
  }

  boolean triggersAvailable() {
    if (!mapped.isConnected()) return false;
    int required = !DriverStationCompatibility.isNi() ? (1 << 4) | (1 << 5)
        : mapped.playStation() ? (1 << 3) | (1 << 4) : (1 << 2) | (1 << 3);
    return (mapped.getHID().getAxesAvailable() & required) == required;
  }

  private static final class MappedGamepad extends Gamepad {
    MappedGamepad(int port) {
      super(port);
    }

    boolean playStation() {
      String forced = System.getProperty("numbers.niController", "auto");
      if ("playstation".equals(forced)) return true;
      if ("xbox".equals(forced)) return false;
      GenericHID hid = getHID();
      var type = hid.getGamepadType();
      String name = hid.getName().toLowerCase(Locale.ROOT);
      if (type == GenericHID.HIDType.XBOX_360 || type == GenericHID.HIDType.XBOX_ONE
          || name.contains("xbox")) return false;
      // PS4 and PS5 use the same NI axes/buttons for all Numbers controls. NI may report the generic
      // "Wireless Controller" name instead of the newer HID type; support that official Sony name.
      return type == GenericHID.HIDType.PS4 || type == GenericHID.HIDType.PS5
          || name.contains("dualsense") || name.contains("dualshock")
          || name.contains("ps4") || name.contains("ps5") || name.contains("wireless controller");
    }

    @Override
    public double getAxis(Axis axis) {
      if (!DriverStationCompatibility.isNi()) return super.getAxis(axis);
      GenericHID hid = getHID();
      if (!hid.isConnected()) return 0.0;
      boolean ps = playStation();
      int raw = ps ? switch (axis) {
        case LEFT_X -> NiDsPS5Controller.Axis.LEFT_X.value;
        case LEFT_Y -> NiDsPS5Controller.Axis.LEFT_Y.value;
        case RIGHT_X -> NiDsPS5Controller.Axis.RIGHT_X.value;
        case RIGHT_Y -> NiDsPS5Controller.Axis.RIGHT_Y.value;
        case LEFT_TRIGGER -> NiDsPS5Controller.Axis.L2.value;
        case RIGHT_TRIGGER -> NiDsPS5Controller.Axis.R2.value;
      } : switch (axis) {
        case LEFT_X -> NiDsXboxController.Axis.LEFT_X.value;
        case LEFT_Y -> NiDsXboxController.Axis.LEFT_Y.value;
        case RIGHT_X -> NiDsXboxController.Axis.RIGHT_X.value;
        case RIGHT_Y -> NiDsXboxController.Axis.RIGHT_Y.value;
        case LEFT_TRIGGER -> NiDsXboxController.Axis.LEFT_TRIGGER.value;
        case RIGHT_TRIGGER -> NiDsXboxController.Axis.RIGHT_TRIGGER.value;
      };
      if ((hid.getAxesAvailable() & (1 << raw)) == 0) return 0.0;
      double value = hid.getRawAxis(raw);
      if (!Double.isFinite(value)) return 0.0;
      // Sony NI trigger axes are [-1,1]; Xbox and SDL triggers are [0,1]. Sticks keep their sign.
      if (axis == Axis.LEFT_TRIGGER || axis == Axis.RIGHT_TRIGGER) {
        return Math.max(0.0, Math.min(1.0, ps ? (value + 1.0) * 0.5 : value));
      }
      return value;
    }

    @Override
    public boolean getButton(Button button) {
      return DriverStationCompatibility.isNi() ? logicalButton(button.value) : super.getButton(button);
    }

    boolean logicalButton(int button) {
      GenericHID hid = getHID();
      if (!hid.isConnected()) return false;
      if (button >= Button.DPAD_UP.value && button <= Button.DPAD_RIGHT.value) {
        int mask = switch (button) {
          case 11 -> 1; // POVDirection.UP
          case 12 -> 4; // DOWN
          case 13 -> 8; // LEFT
          case 14 -> 2; // RIGHT
          default -> 0;
        };
        return hid.getPOVsAvailable() != 0 && (hid.getPOV().value & mask) != 0;
      }
      int raw = playStation() ? switch (button) {
        case 0 -> NiDsPS5Controller.Button.CROSS.value;
        case 1 -> NiDsPS5Controller.Button.CIRCLE.value;
        case 2 -> NiDsPS5Controller.Button.SQUARE.value;
        case 3 -> NiDsPS5Controller.Button.TRIANGLE.value;
        case 4 -> NiDsPS5Controller.Button.CREATE.value;
        case 5 -> NiDsPS5Controller.Button.PS.value;
        case 6 -> NiDsPS5Controller.Button.OPTIONS.value;
        case 7 -> NiDsPS5Controller.Button.L3.value;
        case 8 -> NiDsPS5Controller.Button.R3.value;
        case 9 -> NiDsPS5Controller.Button.L1.value;
        case 10 -> NiDsPS5Controller.Button.R1.value;
        case 20 -> NiDsPS5Controller.Button.TOUCHPAD.value;
        default -> -1;
      } : switch (button) {
        case 0 -> NiDsXboxController.Button.A.value;
        case 1 -> NiDsXboxController.Button.B.value;
        case 2 -> NiDsXboxController.Button.X.value;
        case 3 -> NiDsXboxController.Button.Y.value;
        case 4 -> NiDsXboxController.Button.BACK.value;
        case 6 -> NiDsXboxController.Button.START.value;
        case 7 -> NiDsXboxController.Button.LEFT_STICK.value;
        case 8 -> NiDsXboxController.Button.RIGHT_STICK.value;
        case 9 -> NiDsXboxController.Button.LEFT_BUMPER.value;
        case 10 -> NiDsXboxController.Button.RIGHT_BUMPER.value;
        default -> -1;
      };
      return raw >= 0 && (hid.getButtonsAvailable() & (1L << raw)) != 0 && hid.getRawButton(raw);
    }
  }
}
