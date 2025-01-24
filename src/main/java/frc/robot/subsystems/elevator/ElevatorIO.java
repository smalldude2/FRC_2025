package frc.robot.subsystems.elevator;

import org.littletonrobotics.junction.AutoLog;

public interface ElevatorIO {
  @AutoLog
  public static class ElevatorIOInputs {
    public boolean connected = false;
    public double positionMeters = 0.0;
    public double velocityMetersPerSec = 0.0;
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;

    public boolean lowerLimitSwitch = false;
    public boolean upperLimitSwitch = false;
  }

  public default void updateInputs(ElevatorIOInputs inputs) {}

  /** Set the elevator motor height setpoint. */
  public default void setHeightMeters(double meters) {}

  /** Run the elevator motor at the specified open loop value. */
  public default void setOpenLoop(double output) {}

  /** Run the elevator motor's home position. */
  public default void setHome() {}
}
