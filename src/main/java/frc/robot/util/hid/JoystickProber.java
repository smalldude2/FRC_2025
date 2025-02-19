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
import java.util.HashSet;
import java.util.List;

/**
 * This class implements auto detecting the available joysticks
 *
 * <p>Algorithm: For each `SmartHID`s that do not match their desired joysticks - Look for exact
 * matches that arent already taken - If there is no exact match, assign available joysticks in
 * registration order - If that fails, assign designated fall back
 */
// This is only a subsystem so we have a periodic method
class JoystickProber implements Subsystem {
  static JoystickProber INSTANCE = new JoystickProber();

  private final List<WeakReference<SmartHID>> hidList = new ArrayList<>();
  private static final Time PROBE_INTERVAL = Seconds.of(1.0);
  private static final Time WARN_DISCONNECTED_INTERVAL = Seconds.of(3.0);
  private double lastProbeTimestamp = 0.0;
  private double lastWarnDisconnectedTimestamp = 0.0;

  private JoystickProber() {
    CommandScheduler.getInstance().registerSubsystem(this);
  }

  void registerHID(SmartHID hid) {
    hidList.add(new WeakReference<SmartHID>(hid));
  }

  @Override
  public void periodic() {
    // Remove any `SmartHID`s that got garbage collected
    hidList.removeIf((reference) -> reference.get() == null);

    probeControllers();
    warnDisconnected();
  }

  /** Pairs available joysticks with `SmartHID` objects */
  private void probeControllers() {
    // Only probe if the `PROBE_INTERVAL` has elapsed
    double timestampNow = Timer.getTimestamp();
    if (timestampNow - lastProbeTimestamp < PROBE_INTERVAL.in(Seconds)) {
      return;
    }
    lastProbeTimestamp = timestampNow;

    // Make a list of all `SmartHID`s
    List<SmartHID> hids = new ArrayList<>();
    for (var hidRef : hidList) {
      SmartHID hid = hidRef.get();

      // It shouldnt be null but lets check anyways
      // Garbage collection might happen asynchronously
      if (hid == null) {
        continue;
      }

      hids.add(hid);
    }

    // Make a list of all available controllers
    List<GenericHID> controllers = new ArrayList<>();
    for (int stick = 0; stick < DriverStation.kJoystickPorts; stick++) {
      if (DriverStation.isJoystickConnected(stick)) {
        controllers.add(new GenericHID(stick));
      }
    }

    // Now we try to match each SmartHID to the most appropriate backend
    HashSet<SmartHID> alreadyMatched = new HashSet<>();

    // Check for any exact matches
    for (SmartHID hid : hids) {
      for (GenericHID controller : controllers) {
        // Check if this controller is a match
        if (hid.matches(controller)) {
          // Remove the controller from the list of avaible controllers so it isnt given
          // to multiple hids
          controllers.remove(controller);

          // Actually tell this hid to use this controller as its backend
          hid.setBackend(controller);

          // We cant just remove the hid from `hids` since that would cause a concurrent
          // modify exception but we need to make sure we dont try to match it again, add
          // it to the set of already matched hids
          alreadyMatched.add(hid);

          // We already matched and we shouldnt try to match this hid agaisnt any lower
          // controllers. We are always meant to prefer the first match
          break;
        }
      }
    }

    // Best effort matching
    for (SmartHID hid : hids) {
      // Try to match the first remaing controller if this hid hasnt already been
      // matched and we havent already matched all the available controllers
      if (!alreadyMatched.contains(hid) && !controllers.isEmpty()) {
        // Lookup the first controller
        GenericHID controller = controllers.get(0);

        // Remove the controller from the list of avaible controllers so it isnt given
        // to multiple hids
        controllers.remove(controller);

        // Actually tell this hid to use this controller as its backend
        hid.setBackend(controller);

        // We cant just remove the hid from `hids` since that would cause a concurrent
        // modify exception but we need to make sure we dont try to match it again, add
        // it to the set of already matched hids
        alreadyMatched.add(hid);
      }
    }

    // Clear backend for any remaining controllers
    for (SmartHID hid : hids) {
      // If this hid hasent been matched by now, then there are no posible matches
      if (!alreadyMatched.contains(hid)) {
        // Sanity check that there are indeed no valid matches
        if (!controllers.isEmpty()) {
          throw new RuntimeException("This should be unreachable");
        }

        // Tell the hid that it has no backend
        hid.setBackend(null);
      }
    }
  }

  private void warnDisconnected() {
    double timestampNow = Timer.getTimestamp();
    if (timestampNow - lastWarnDisconnectedTimestamp < WARN_DISCONNECTED_INTERVAL.in(Seconds)) {
      return;
    }
    lastWarnDisconnectedTimestamp = timestampNow;

    // Iterate over each `SmartHID` and check if its connected
    for (var hidRef : hidList) {
      SmartHID hid = hidRef.get();

      // It shouldnt be null but lets check anyways
      // Garbage collection might happen asynchronously
      if (hid == null) {
        continue;
      }

      if (!hid.isConnected()) {
        DriverStation.reportWarning(hid.getPurpose() + " is not available", false);
      }
    }
  }
}
