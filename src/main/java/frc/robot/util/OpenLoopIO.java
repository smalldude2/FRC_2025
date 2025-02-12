package frc.robot.util;

import edu.wpi.first.units.measure.Voltage;

public interface OpenLoopIO {
  /** Run the motor at the specified voltage. */
  public void setOpenLoop(Voltage output);
}
