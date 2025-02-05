package frc.robot.subsystems.intake.coral;

import org.littletonrobotics.junction.AutoLog;

public interface CoralIntakeIO {
  @AutoLog
  public static class CoralIntakeIOInputs {
    public boolean connected = false;
    public double position = 0.0;
    public double velocity = 0.0;
    public double appliedVolts = 0.0;
    public double currentSupplyAmps = 0.0;
    public double currentStatorAmps = 0.0;
  }

  public void updateInputs(CoralIntakeIOInputs inputs);

  /** Run the elevator motor at the specified open loop value. */
  public void setOpenLoop(double output);

  public class CoralIntakeIONoop implements CoralIntakeIO {
    @Override
    public void updateInputs(CoralIntakeIOInputs inputs) {}

    @Override
    public void setOpenLoop(double output) {}
  }
}
