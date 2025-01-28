package frc.robot.subsystems.elevator;

import org.littletonrobotics.junction.AutoLog;

public interface ElevatorIO {
  @AutoLog
  public static class ElevatorIOInputs {
    public boolean connected = false;
    public double positionMeters = 0.0;
    public double velocityMetersPerSec = 0.0;
    public double appliedVolts = 0.0;
    public double currentSupplyAmps = 0.0;
    public double currentStatorAmps = 0.0;

    public boolean forwardLimitSwitch = false;
    public boolean reverseLimitSwitch = false;
  }

  public void updateInputs(ElevatorIOInputs inputs);

  /** Set the elevator motor height setpoint. */
  public void setHeightMeters(double meters);

  /** Run the elevator motor at the specified open loop value. */
  public void setOpenLoop(double output);

  /** Run the elevator motor's home position. */
  public void setHome();

  public class ElevatorIONoop implements ElevatorIO {
    @Override
    public void updateInputs(ElevatorIOInputs inputs) {}

    @Override
    public void setHeightMeters(double meters) {}

    @Override
    public void setOpenLoop(double output) {}

    @Override
    public void setHome() {}
  }
}
