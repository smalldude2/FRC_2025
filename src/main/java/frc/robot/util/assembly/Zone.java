package frc.robot.util.assembly;

import edu.wpi.first.units.Measure;
import edu.wpi.first.units.Unit;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.stream.Collectors;

/**
 * Repersents a constraint on valid setpoints
 *
 * <p>Defines what range of setpoints are valid for a given position of this assembly's parent
 */
public record Zone<PosUnit extends Unit, ParentPosUnit extends Unit>(
    Measure<ParentPosUnit> parentPosition, Range<PosUnit> range, BooleanSupplier isActive) {
  /** Convenience function for the min setpoint allowed at this point */
  public Measure<PosUnit> min() {
    return range().min();
  }

  /** Convenience function for the max setpoint allowed at this point */
  public Measure<PosUnit> max() {
    return range().max();
  }

  /** Creates a zone at the provider position with the provided range of valid setpoints */
  public static <PosUnit extends Unit, ParentPosUnit extends Unit> Zone<PosUnit, ParentPosUnit> of(
      Measure<ParentPosUnit> parentPosition, Range<PosUnit> validSetpoints) {
    return new Zone<>(parentPosition, validSetpoints, () -> true);
  }

  /**
   * Creates a zone at the provider position with the provided range of valid setpoints that is only
   * active when the supplier `isActive` returns true
   */
  public static <PosUnit extends Unit, ParentPosUnit extends Unit> Zone<PosUnit, ParentPosUnit> of(
      Measure<ParentPosUnit> parentPosition,
      Range<PosUnit> validSetpoints,
      BooleanSupplier isActive) {
    return new Zone<>(parentPosition, validSetpoints, isActive);
  }

  /**
   * Returns a zone that is only active when BOTH the origional would have been active AND
   * `isActive` return true
   */
  public Zone<PosUnit, ParentPosUnit> andCondition(BooleanSupplier isActive) {
    return new Zone<>(
        parentPosition, range, () -> isActive.getAsBoolean() && this.isActive.getAsBoolean());
  }

  /**
   * A version of {@link #andCondition(BooleanSupplier)} that operates element wise on a list
   *
   * @see #andCondition(BooleanSupplier)
   */
  public static <PosUnit extends Unit, ParentPosUnit extends Unit>
      List<Zone<PosUnit, ParentPosUnit>> andConditionBulk(
          List<Zone<PosUnit, ParentPosUnit>> zones, BooleanSupplier isActive) {
    return zones.stream().map((it) -> it.andCondition(isActive)).collect(Collectors.toList());
  }
}
