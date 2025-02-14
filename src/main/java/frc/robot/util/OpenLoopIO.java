package frc.robot.util;

import edu.wpi.first.units.measure.Voltage;

/**
 * An interface that repersents a device (usually a motor controller) that can be driven in open
 * loop mode
 *
 * <p>Mainly for the open loop testing mode
 */
public interface OpenLoopIO {
  /**
   * Run the motor in open loop mode at the specified voltage.
   *
   * @param voltage The voltage to provide to the device
   */
  public void setOpenLoop(Voltage output);
}
