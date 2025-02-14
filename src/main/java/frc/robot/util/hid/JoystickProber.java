package frc.robot.util.hid;

import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.lang.ref.WeakReference;
import java.util.ArrayList;
import java.util.List;

/**
 * This class implements auto detecting the avaible joysticks
 *
 * <p>Algorithm: For each `SmartHID`s that do not match their desired joysticks - Look for exact
 * matches that arent already taken - If there is no exact match, assign avaible joysticks in
 * registration order - If that fails, assign designated fall back
 */
class JoystickProber implements Subsystem {
  static JoystickProber INSTANCE = new JoystickProber();

  private final List<WeakReference<SmartHID>> hidList = new ArrayList<>();
  private static final Time PROBE_INTERVAL = Seconds.of(1.0);
  private double lastProbeTimestamp = 0.0;

  JoystickProber() {
    CommandScheduler.getInstance().registerSubsystem(this);
  }

  void registerHID(SmartHID hid) {
    hidList.add(new WeakReference<SmartHID>(hid));
  }

  @Override
  public void periodic() {
    // Remove any `SmartHID`s that got garbage collected
    hidList.removeIf((reference) -> reference.get() == null);

    // Only probe if the `PROBE_INTERVAL` has elapsed
    double timestampNow = Timer.getTimestamp();
    if (timestampNow - lastProbeTimestamp < PROBE_INTERVAL.in(Seconds)) {
      return;
    }
    lastProbeTimestamp = timestampNow;

    // List of `SmartHID`s that need to be assigned a backend
    List<SmartHID> toProbe = new ArrayList<>();
    // List of available controllers
    List<GenericHID> controllers = new ArrayList<>();

    // Add all connected controllers to `controllers`
    for (int stick = 0; stick < DriverStation.kJoystickPorts; stick++) {
      if (DriverStation.isJoystickConnected(stick)) {
        controllers.add(new GenericHID(stick));
      }
    }

    // Build the lists of `SmartHID`s that need probing and remove controllers that
    // are already taken by a `SmartHID`
    for (var hidRef : hidList) {
      SmartHID hid = hidRef.get();

      // It shouldnt be null but lets check anyways
      // Garbage collection might happen asynchronously
      if (hid == null) {
        continue;
      }

      // If the `SmartHID`s already has an exact match, add it to taken
      // Other wise add it to to probe
      if (hid.shouldProbe()) {
        toProbe.add(hid);
      } else {
        controllers.removeIf((controller) -> controller.getPort() == hid.getPort());
      }
    }

    // Assign the remaining controllers to each `SmartHID`
    for (SmartHID hid : toProbe) {
      GenericHID matched = null;

      // Check for any exact matches
      for (GenericHID controller : controllers) {
        if (hid.matches(controller)) {
          // Exact match found
          matched = controller;
          break;
        }
      }

      // Best effort matching
      if (matched == null && !controllers.isEmpty()) {
        matched = controllers.get(0);
      }

      // Update backend
      if (matched != null) {
        controllers.remove(matched);
      }
      hid.setBackend(matched);
    }
  }
}
