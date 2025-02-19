package frc.robot.util.assembly;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.units.Measure;
import edu.wpi.first.units.Unit;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.function.Consumer;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Assembly<PosUnit extends Unit> {
  // This is used by the AutoLogOutput annotation on `getComponentPoses` but the
  // compiler doesnt know about that since its accessed with java reflection
  @SuppressWarnings("unused")
  private final String name;

  // Function that returns the currently observered position
  private final Supplier<Measure<PosUnit>> positionSupplier;
  // Function that updates the mechanism's current setpoiny
  private final Consumer<Measure<PosUnit>> setpointConsumer;
  // State that tracks the ideal setpoint for this mechanism. This is used to
  // determine the nearest setpoint to the ideal one that is permitted by the
  // exclusion zones
  private Optional<Measure<PosUnit>> idealSetpoint = Optional.empty();

  // Package-private so that `ExclusionBuilder` has access
  Optional<Parent<PosUnit, ? extends Unit>> parent = Optional.empty();
  List<Component> components = new ArrayList<>();

  /** Constructs a new assembly with the provided name, position supplier, and setpoint consumer */
  @SuppressWarnings("unchecked")
  public <C extends Measure<PosUnit>> Assembly(
      String name, Supplier<Measure<PosUnit>> positionSupplier, Consumer<C> setpointConsumer) {
    this.name = name;
    this.positionSupplier = positionSupplier;
    this.setpointConsumer = (value) -> setpointConsumer.accept((C) value);
  }

  /**
   * Constructs a new assembly with the provided position supplier and setpoint consumer. The name
   * is taken to be the provided subsystem's name
   */
  public <C extends Measure<PosUnit>> Assembly(
      Subsystem subsystem,
      Supplier<Measure<PosUnit>> positionSupplier,
      Consumer<C> setpointConsumer) {
    this(subsystem.getName(), positionSupplier, setpointConsumer);
  }

  /**
   * Allows setting another Assembly as the logical parent of this Assembly
   *
   * <p>This method returns a builder that allows defining constraints on this assembly's position
   * setpoint based on its parent's observered position
   *
   * <p>The use the last child component of the provided parent is used as the parent for the first
   * component of this assembly
   *
   * <p>No action is taken until {@link ExclusionBuilder#build()} is called, and when the builder is
   * finalized, the components list of the parent becomes immutable
   *
   * <p>This function should be called after all components are added to both assemblies
   */
  public <ParentPosUnit extends Unit> ExclusionBuilder<PosUnit, ParentPosUnit> withParent(
      Assembly<ParentPosUnit> other) {
    Objects.requireNonNull(other, "The parent assembly must not be null");

    return new ExclusionBuilder<>(this, other);
  }

  /**
   * Adds a component to this assembly
   *
   * <p>Automatically handles parenting the component
   */
  public Assembly<PosUnit> addComponent(Component component) {
    if (!this.components.isEmpty()) {
      int lastIdx = components.size() - 1;
      Component parent = components.get(lastIdx);

      component.withParent(parent);
    }
    components.add(component);
    return this;
  }

  /**
   * Returns an array of each component's respective positions
   *
   * <p>Automagically logged by advantage kit
   */
  @AutoLogOutput(key = "{name}/ComponentPoses")
  public Pose3d[] getComponentPoses() {
    Pose3d[] poses = new Pose3d[components.size()];

    for (int i = 0; i < components.size(); i++) {
      poses[i] = components.get(i).getPose3d();
    }

    return poses;
  }

  /**
   * Sets the assembly's "ideal" setpoint
   *
   * <p>The assembly will try to move as closely to that setpoint as possible within the constraints
   * of the relevatn exclusion zones
   *
   * <p>If we hit an exclusion zone, we will stop at the boundry of the exclusion zone, and the
   * subsystem's setpoint will be continouslly adjusted such that it is at the closest legal
   * position to the setpoint
   *
   * <p>If we are between two exclusion zone definitions, the boundy is determined by linearly
   * interpolating along the relevant edge
   *
   * <p>IMPORTANT: This method should not be directly called by a command or similar. This should be
   * used in the subsystem's implementation of its "go to setpoint" method after vaidating the
   * provided setpoint is within the hardware's max limits
   */
  public void updateSetpoint(Measure<PosUnit> setpoint) {
    this.idealSetpoint = Optional.of(setpoint);
  }

  /**
   * Controls if the assembly should actively try to reach its "ideal" setpoint
   *
   * <p>This method should be called before trying to stop movement of the assembly
   *
   * <p>IMPORTANT: This method should not be directly called by a command or similar. This should be
   * used in the subsystem's "stop" method
   */
  public void clearSetpoint() {
    this.idealSetpoint = Optional.empty();
  }

  /**
   * Returns true when the observed position of this assambly is within `tolerance` of the ideal
   * setpoint
   */
  public boolean isAtSetpoint(Measure<PosUnit> tolerance) {
    if (idealSetpoint.isPresent()) {
      return positionSupplier.get().isNear(idealSetpoint.get(), tolerance);
    } else {
      return false;
    }
  }

  /**
   * This method implements the ideal setpoint tracking logic
   *
   * <p>IMPORTANT: This method should not be directly called by a command or similar. This should be
   * used in the subsystem's "periodic" method
   */
  public void periodic() {
    if (idealSetpoint.isEmpty()) {
      return;
    }

    Measure<PosUnit> setpoint;
    if (!parent.isEmpty()) {
      setpoint = calculatePossibleSetpoint(idealSetpoint.get(), parent.get());
    } else {
      setpoint = idealSetpoint.get();
    }

    Logger.recordOutput(name + "/ClampedSetpoint", setpoint);
    setpointConsumer.accept(setpoint);
  }

  /**
   * Determines the valid setpoint closest to the ideal setpoint
   *
   * <p>Looks for the nearest constrant strictly greater than and strictly less than the parent's
   * position
   *
   * <p>if two constraints are found, lerp to find the constraint at this point
   *
   * <p>if one constraints is found, assume that it is also the constraint at the current point
   *
   * <p>if zero constraints are found, assume that any set point is valid and return the ideal
   * setpoint
   *
   * <p>then clamp the ideal setpoint to be with in the determined constraints and return then
   * constrained setpoint
   */
  @SuppressWarnings("unchecked")
  private <ParentPosUnit extends Unit> Measure<PosUnit> calculatePossibleSetpoint(
      Measure<PosUnit> idealSetpoint, Parent<PosUnit, ParentPosUnit> parent) {
    // Get the parent's current position
    Measure<ParentPosUnit> parentPosition = parent.parent().positionSupplier.get();

    Zone<PosUnit, ParentPosUnit> lower = null;
    Zone<PosUnit, ParentPosUnit> higher = null;

    // exclusionZones is sorted, the lower constraint should be the last valid
    // constraint with a position smaller the the observered position, the higher
    // constraint should be the first valid constraint with a position greater than
    // the observed position
    // TODO: Check this logic
    for (Zone<PosUnit, ParentPosUnit> zone : parent.exclusionZones()) {
      // Skip inactive constraints
      if (!zone.isActive().getAsBoolean()) {
        continue;
      }

      // if the position is below the parent's observered position it is a canidate
      // for the lower constraint
      if (zone.parentPosition().lt(parentPosition)) {
        lower = zone;
      } else {
        // Otherwise, we have found the nearest higher constraint and should stop
        // searching
        higher = zone;
        break;
      }
    }

    // Check how many constraints we found
    if (lower != null && higher != null) {
      // We found two constraint and need to compute the constraint at our parent's
      // current position

      // Determine our relative position between both constraints
      double alpha =
          (parentPosition.baseUnitMagnitude() - lower.parentPosition().baseUnitMagnitude())
              / (higher.parentPosition().baseUnitMagnitude()
                  - lower.parentPosition().baseUnitMagnitude());

      // Calculate the max and min allowed position at this point
      double min =
          MathUtil.interpolate(
              lower.min().baseUnitMagnitude(), higher.min().baseUnitMagnitude(), alpha);
      double max =
          MathUtil.interpolate(
              lower.max().baseUnitMagnitude(), higher.max().baseUnitMagnitude(), alpha);

      // Clamp the idealSetpoint to be within that range
      double magnitude = MathUtil.clamp(idealSetpoint.baseUnitMagnitude(), min, max);

      // Convert the clamped setpoint into a measure
      return (Measure<PosUnit>) idealSetpoint.unit().ofBaseUnits(magnitude);
    } else if (lower != null || higher != null) {
      // We found one constraint, use as is

      // Identify which constraint is the non-null one
      Zone<PosUnit, ParentPosUnit> bounds = lower != null ? lower : higher;

      // Clamp the idealSetpoint to be within that range
      double magnitude =
          MathUtil.clamp(
              idealSetpoint.baseUnitMagnitude(),
              bounds.min().baseUnitMagnitude(),
              bounds.max().baseUnitMagnitude());

      // Convert the clamped setpoint into a measure
      return (Measure<PosUnit>) idealSetpoint.unit().ofBaseUnits(magnitude);
    } else {
      // We didnt find any constraints, simply return the idealSetpoint

      return idealSetpoint;
    }
  }

  /**
   * This record holds a reference to this Assembly's parent and its exclusion zones with respect to
   * that parent
   *
   * <p>The main purpose of this is to show the compiler that the units of the parent and the parent
   * component are the same, which would not otherwise be captured due to type erasure
   */
  // Package-private so that `ExclusionBuilder` has access
  record Parent<PosUnit extends Unit, ParentPosUnit extends Unit>(
      Assembly<ParentPosUnit> parent, List<Zone<PosUnit, ParentPosUnit>> exclusionZones) {}
}
