package frc.robot.util.assembly;

import edu.wpi.first.units.Measure;
import edu.wpi.first.units.Unit;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Optional;

/**
 * Adds a new exclusion zone to this assembly
 *
 * <p>Exclusion zones place limits on this assembly's allowed setpoints based on the position of its
 * parent. The limits are determined by identifying the nearest pair of exclusion zones and linearly
 * interpolating between its bounds
 */
public class ExclusionBuilder<PosUnit extends Unit, ParentPosUnit extends Unit> {
  private final Assembly<PosUnit> assembly;
  private final Assembly<ParentPosUnit> parent;

  private final List<Zone<PosUnit, ParentPosUnit>> exclusionZones = new ArrayList<>();

  public ExclusionBuilder(Assembly<PosUnit> assembly, Assembly<ParentPosUnit> parent) {
    this.assembly = assembly;
    this.parent = parent;
  }

  /**
   * Adds a constraint to the child's possible setpoints
   *
   * @see Assembly#updateSetpoint(Measure)
   */
  public ExclusionBuilder<PosUnit, ParentPosUnit> addExclusionZone(
      Zone<PosUnit, ParentPosUnit> zone) {
    exclusionZones.add((Zone<PosUnit, ParentPosUnit>) zone);
    return this;
  }

  /**
   * Adds a list of exclusion zones to this relationship
   *
   * @see ExclusionBuilder#addExclusionZone(Zone)
   */
  public ExclusionBuilder<PosUnit, ParentPosUnit> addExclusionZones(
      List<Zone<PosUnit, ParentPosUnit>> zones) {
    exclusionZones.addAll((List<Zone<PosUnit, ParentPosUnit>>) zones);
    return this;
  }

  /**
   * Updated the parent of the child assembly, inserts the exclusion zones, and reparents the first
   * component of the child to the last component ot the parent
   *
   * <p>Also makes the list of components stored in the parent immutable
   */
  public Assembly<PosUnit> build() {
    // Make the parent's components immutable so that the component we used as a
    // parent is always the last component
    parent.components = List.copyOf(parent.components);

    // Parent the first component of this assamnly to the last component of the
    // parent assembly
    if (!assembly.components.isEmpty() && !parent.components.isEmpty()) {
      int otherLastIdx = parent.components.size() - 1;
      Component parentLastChild = parent.components.get(otherLastIdx);
      Component thisFirstChild = assembly.components.get(0);

      thisFirstChild.withParent(parentLastChild);
    }

    // Sort our `exclusionZones` to up hold the invariant expected by
    // Assembly#calculatePossibleSetpoint()
    exclusionZones.sort(Comparator.comparing((it) -> it.parentPosition()));

    // Set the new parent and exclusionZones in this assambly
    // We make the exclusionZones immutable to gurantee that they are always sorted
    assembly.parent = Optional.of(new Assembly.Parent<>(parent, List.copyOf(exclusionZones)));

    return assembly;
  }
}
