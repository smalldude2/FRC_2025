package frc.robot.util.assembly;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.Measure;
import edu.wpi.first.units.Unit;

/** Repersents a range of valid setpoints */
public record Range<PosUnit extends Unit>(Measure<PosUnit> min, Measure<PosUnit> max) {
  public static <PosUnit extends Unit> Range<PosUnit> of(
      Measure<PosUnit> min, Measure<PosUnit> max) {
    return new Range<>(min, max);
  }

  @SuppressWarnings("unchecked")
  public static <PosUnit extends Unit> Range<PosUnit> unconstrained(PosUnit unit) {
    Measure<PosUnit> max = (Measure<PosUnit>) unit.ofBaseUnits(Double.POSITIVE_INFINITY);
    Measure<PosUnit> min = max.unaryMinus();

    return new Range<>(min, max);
  }

  /** Constrains the provided point to be witin this zone */
  @SuppressWarnings("unchecked")
  public Measure<PosUnit> constrain(Measure<PosUnit> point) {
    // Clamp the idealSetpoint to be within that range
    double magnitude =
        MathUtil.clamp(
            point.baseUnitMagnitude(), min().baseUnitMagnitude(), max().baseUnitMagnitude());

    // Convert the clamped setpoint into a measure
    return (Measure<PosUnit>) point.unit().ofBaseUnits(magnitude);
  }
}
