package frc.robot.util.assembly;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import java.util.Optional;
import java.util.function.Supplier;

/**
 * Repersents a component of an Assembly that has a corresponding 3d model in advantage scope, and
 * moves relative to its parent
 */
public class Component {
  private Optional<Component> parent = Optional.empty();
  private final Supplier<Transform3d> relativePositionSupplier;

  /** Creates a component from a transform supplier */
  public Component(Supplier<Transform3d> relativePositionSupplier) {
    this.relativePositionSupplier = relativePositionSupplier;
  }

  /** Sets the parent component that the transform is relative to */
  public Component withParent(Component parent) {
    this.parent = Optional.ofNullable(parent);
    return this;
  }

  /**
   * Determines this assembly's position in 3d space by recursively summing the relative positions
   * of its parents
   */
  // TODO: Consider caching output and invalidating once per cycle
  public Pose3d getPose3d() {
    Pose3d parentPose = parent.map(Component::getPose3d).orElse(Pose3d.kZero);
    return parentPose.plus(relativePositionSupplier.get());
  }
}
