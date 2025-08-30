package frc.robot.util.hid;

import edu.wpi.first.math.Pair;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.GenericHID.HIDType;
import edu.wpi.first.wpilibj.event.EventLoop;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.util.Elastic;
import frc.robot.util.Log;
import java.util.HashMap;
import java.util.Map;
import java.util.PrimitiveIterator;
import java.util.Set;
import java.util.stream.Collectors;

public class SmartHID {
  private final String purpose;
  private final Set<String> preferedController;
  private final EventLoop loop;
  private final Alert noBackendAlert;
  private final Alert suboptimalBackendAlert;
  private final Elastic.Notification notificationConnected =
      new Elastic.Notification(
          Elastic.Notification.NotificationLevel.INFO, "Joysticks Connected", "");
  private final Elastic.Notification notificationDisconnected =
      new Elastic.Notification(
          Elastic.Notification.NotificationLevel.WARNING, "Joysticks Disconnected", "");

  private GenericHID backend;
  private String cachedControllerName = "";

  public SmartHID(String purpose, Set<String> preferedController, EventLoop loop) {
    this.purpose = purpose;
    this.preferedController =
        preferedController.stream().map(SmartHID::stripName).collect(Collectors.toSet());
    this.loop = loop;

    // Create an alert to indicate when joysticks are not found
    this.noBackendAlert = new Alert("Joysticks for '" + purpose + "' not found", AlertType.kError);
    this.suboptimalBackendAlert =
        new Alert("Joysticks for '" + purpose + "' have subpotimal backend", AlertType.kWarning);
    this.noBackendAlert.set(true);

    setBackend(null);

    JoystickProber.INSTANCE.registerHID(this);
  }

  public SmartHID(String purpose, Set<String> preferedController) {
    this(purpose, preferedController, CommandScheduler.getInstance().getDefaultButtonLoop());
  }

  public String getPurpose() {
    return purpose;
  }

  //
  // Package-Private interface for `JoystickProber`
  //

  boolean shouldProbe() {
    return !matches(backend);
  }

  boolean matches(GenericHID hid) {
    return hid != null
        && hid.isConnected()
        && preferedController.contains(stripName(hid.getName()));
  }

  void setBackend(GenericHID hid) {
    // Log when the joysticks are connected and disconnected
    if (hid != null && (backend == null || hid.getPort() != backend.getPort())) {
      String name = stripName(hid.getName());
      Log.logf(
          "Connected '%s' to '%s' (%s) on port %d with %d axis, %d POVs, and %d buttons",
          purpose,
          name,
          hid.getType().toString(),
          hid.getPort(),
          hid.getAxisCount(),
          hid.getPOVCount(),
          hid.getButtonCount());
      cachedControllerName = name;

      Elastic.sendNotification(
          notificationConnected.withDescription("'" + purpose + "' connected to '" + name + "'"));
    } else if (hid == null && backend != null) {
      Log.logf("Disconnected '%s' from '%s'", cachedControllerName, purpose);

      Elastic.sendNotification(
          notificationDisconnected.withDescription(
              "'" + purpose + "' lost connection to '" + cachedControllerName + "'"));
    }

    // Update the missing joysticks alerts
    noBackendAlert.set(hid == null);
    if (hid != null && !matches(hid)) {
      suboptimalBackendAlert.setText(
          "Joysticks for '" + purpose + "' have subpotimal backend (" + cachedControllerName + ")");
      suboptimalBackendAlert.set(true);
    } else {
      suboptimalBackendAlert.set(false);
    }

    backend = hid;
  }

  private static String stripName(String name) {
    name = name.strip();
    StringBuilder sb = new StringBuilder(name.length());
    PrimitiveIterator.OfInt iter = name.chars().iterator();

    char last = 0;
    for (; iter.hasNext(); ) {
      char c = (char) iter.nextInt();
      if ((c >= 'A' && c <= 'Z')
          || (c >= 'a' && c <= 'z')
          || (c >= '0' && c <= '9')
          || (c == '-')
          || (c == ' ' && last != ' ')) {
        last = c;
        sb.append(c);
      }
    }

    return sb.toString();
  }

  //
  // Private interface for reading values from a maybe null controller backend
  //

  @FunctionalInterface
  private interface ReadBool {
    boolean read(GenericHID hid);
  }

  private boolean readBool(ReadBool reader) {
    if (backend != null) {
      return reader.read(backend);
    } else {
      return false;
    }
  }

  @FunctionalInterface
  private interface ReadDouble {
    double read(GenericHID hid);
  }

  private double readDouble(ReadDouble reader) {
    if (backend != null) {
      return reader.read(backend);
    } else {
      return 0.0;
    }
  }

  //
  // Every thing below this line is modified from CommandGenericHID
  //

  private final Map<Integer, Trigger> m_buttonCache = new HashMap<>();
  private final Map<Pair<Integer, Double>, Trigger> m_axisLessThanCache = new HashMap<>();
  private final Map<Pair<Integer, Double>, Trigger> m_axisGreaterThanCache = new HashMap<>();
  private final Map<Pair<Integer, Double>, Trigger> m_axisMagnitudeGreaterThanCache =
      new HashMap<>();
  private final Map<Integer, Trigger> m_povCache = new HashMap<>();

  /**
   * Constructs an event instance around this button's digital signal.
   *
   * @param button the button index
   * @return an event instance representing the button's digital signal attached to the {@link
   *     CommandScheduler#getDefaultButtonLoop() default scheduler button loop}.
   * @see #button(int, EventLoop)
   */
  public Trigger button(int button) {
    return m_buttonCache.computeIfAbsent(
        button, k -> new Trigger(loop, () -> readBool((controller) -> controller.getRawButton(k))));
  }

  /**
   * Constructs a Trigger instance based around this angle of the default (index 0) POV on the HID.
   *
   * <p>The POV angles start at 0 in the up direction, and increase clockwise (e.g. right is 90,
   * upper-left is 315).
   *
   * @param angle POV angle in degrees, or -1 for the center / not pressed.
   * @return a Trigger instance based around this angle of a POV on the HID.
   */
  public Trigger pov(int angle) {
    return pov(0, angle);
  }

  /**
   * Constructs a Trigger instance based around this angle of a POV on the HID.
   *
   * <p>The POV angles start at 0 in the up direction, and increase clockwise (e.g. right is 90,
   * upper-left is 315).
   *
   * @param pov index of the POV to read (starting at 0). Defaults to 0.
   * @param angle POV angle in degrees, or -1 for the center / not pressed.
   * @return a Trigger instance based around this angle of a POV on the HID.
   */
  public Trigger pov(int pov, int angle) {
    // angle can be -1, so use 3600 instead of 360
    return m_povCache.computeIfAbsent(
        pov * 3600 + angle,
        k -> new Trigger(loop, () -> readBool((controller) -> controller.getPOV(pov) == angle)));
  }

  /**
   * Constructs a Trigger instance based around the 0 degree angle (up) of the default (index 0) POV
   * on the HID.
   *
   * @return a Trigger instance based around the 0 degree angle of a POV on the HID.
   */
  public Trigger povUp() {
    return pov(0);
  }

  /**
   * Constructs a Trigger instance based around the 45 degree angle (right up) of the default (index
   * 0) POV on the HID.
   *
   * @return a Trigger instance based around the 45 degree angle of a POV on the HID.
   */
  public Trigger povUpRight() {
    return pov(45);
  }

  /**
   * Constructs a Trigger instance based around the 90 degree angle (right) of the default (index 0)
   * POV on the HID.
   *
   * @return a Trigger instance based around the 90 degree angle of a POV on the HID.
   */
  public Trigger povRight() {
    return pov(90);
  }

  /**
   * Constructs a Trigger instance based around the 135 degree angle (right down) of the default
   * (index 0) POV on the HID.
   *
   * @return a Trigger instance based around the 135 degree angle of a POV on the HID.
   */
  public Trigger povDownRight() {
    return pov(135);
  }

  /**
   * Constructs a Trigger instance based around the 180 degree angle (down) of the default (index 0)
   * POV on the HID.
   *
   * @return a Trigger instance based around the 180 degree angle of a POV on the HID.
   */
  public Trigger povDown() {
    return pov(180);
  }

  /**
   * Constructs a Trigger instance based around the 225 degree angle (down left) of the default
   * (index 0) POV on the HID.
   *
   * @return a Trigger instance based around the 225 degree angle of a POV on the HID.
   */
  public Trigger povDownLeft() {
    return pov(225);
  }

  /**
   * Constructs a Trigger instance based around the 270 degree angle (left) of the default (index 0)
   * POV on the HID.
   *
   * @return a Trigger instance based around the 270 degree angle of a POV on the HID.
   */
  public Trigger povLeft() {
    return pov(270);
  }

  /**
   * Constructs a Trigger instance based around the 315 degree angle (left up) of the default (index
   * 0) POV on the HID.
   *
   * @return a Trigger instance based around the 315 degree angle of a POV on the HID.
   */
  public Trigger povUpLeft() {
    return pov(315);
  }

  /**
   * Constructs a Trigger instance based around the center (not pressed) position of the default
   * (index 0) POV on the HID.
   *
   * @return a Trigger instance based around the center position of a POV on the HID.
   */
  public Trigger povCenter() {
    return pov(-1);
  }

  /**
   * Constructs a Trigger instance that is true when the axis value is less than {@code threshold}.
   *
   * @param axis The axis to read, starting at 0
   * @param threshold The value below which this trigger should return true.
   * @return a Trigger instance that is true when the axis value is less than the provided
   *     threshold.
   */
  public Trigger axisLessThan(int axis, double threshold) {
    return m_axisLessThanCache.computeIfAbsent(
        Pair.of(axis, threshold),
        k ->
            new Trigger(
                loop, () -> readBool((controller) -> controller.getRawAxis(axis) < threshold)));
  }

  /**
   * Constructs a Trigger instance that is true when the axis value is greater than {@code
   * threshold}.
   *
   * @param axis The axis to read, starting at 0
   * @param threshold The value above which this trigger should return true.
   * @return a Trigger instance that is true when the axis value is greater than the provided
   *     threshold.
   */
  public Trigger axisGreaterThan(int axis, double threshold) {
    return m_axisGreaterThanCache.computeIfAbsent(
        Pair.of(axis, threshold),
        k ->
            new Trigger(
                loop, () -> readBool((controller) -> controller.getRawAxis(axis) > threshold)));
  }

  /**
   * Constructs a Trigger instance that is true when the axis magnitude value is greater than {@code
   * threshold}, attached to the given loop.
   *
   * @param axis The axis to read, starting at 0
   * @param threshold The value above which this trigger should return true.
   * @param loop the event loop instance to attach the trigger to.
   * @return a Trigger instance that is true when the axis magnitude value is greater than the
   *     provided threshold.
   */
  public Trigger axisMagnitudeGreaterThan(int axis, double threshold) {
    return m_axisMagnitudeGreaterThanCache.computeIfAbsent(
        Pair.of(axis, threshold),
        k ->
            new Trigger(
                loop,
                () -> readBool((controller) -> Math.abs(controller.getRawAxis(axis)) > threshold)));
  }

  /**
   * Get the value of the axis.
   *
   * @param axis The axis to read, starting at 0.
   * @return The value of the axis.
   */
  public double getRawAxis(int axis) {
    return readDouble((controller) -> controller.getRawAxis(axis));
  }

  /**
   * Set the rumble output for the HID. The DS currently supports 2 rumble values, left rumble and
   * right rumble.
   *
   * @param type Which rumble value to set
   * @param value The normalized value (0 to 1) to set the rumble to
   */
  public void setRumble(GenericHID.RumbleType type, double value) {
    if (backend != null) {
      backend.setRumble(type, value);
    }
  }

  /**
   * Get if the HID is connected.
   *
   * @return true if the HID is connected
   */
  public boolean isConnected() {
    if (backend != null) {
      return backend.isConnected();
    } else {
      return false;
    }
  }

  /**
   * Get the type of the HID.
   *
   * @return the type of the HID.
   */
  public HIDType getType() {
    if (backend != null) {
      return backend.getType();
    } else {
      return HIDType.kUnknown;
    }
  }

  /**
   * Get the name of the HID.
   *
   * @return the name of the HID.
   */
  public String getControllerName() {
    if (backend != null) {
      return backend.getName();
    } else {
      return "";
    }
  }

  /**
   * Get the port number of the HID.
   *
   * @return The port number of the HID.
   */
  public int getPort() {
    if (backend != null) {
      return backend.getPort();
    } else {
      return -1;
    }
  }

  /**
   * Get the number of axes for the HID.
   *
   * @return the number of axis for the current HID
   */
  public int getAxisCount() {
    if (backend != null) {
      return backend.getAxisCount();
    } else {
      return 0;
    }
  }

  /**
   * For the current HID, return the number of POVs.
   *
   * @return the number of POVs for the current HID
   */
  public int getPOVCount() {
    if (backend != null) {
      return backend.getPOVCount();
    } else {
      return 0;
    }
  }

  /**
   * For the current HID, return the number of buttons.
   *
   * @return the number of buttons for the current HID
   */
  public int getButtonCount() {
    if (backend != null) {
      return backend.getButtonCount();
    } else {
      return 0;
    }
  }
}
