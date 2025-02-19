package frc.robot.util.assembly;

import edu.wpi.first.units.Measure;
import edu.wpi.first.units.Unit;

/** Repersents a range of valid setpoints */
public record Range<PosUnit extends Unit>(Measure<PosUnit> min, Measure<PosUnit> max) {
  public static <PosUnit extends Unit> Range<PosUnit> of(
      Measure<PosUnit> min, Measure<PosUnit> max) {
    return new Range<>(min, max);
  }
}
