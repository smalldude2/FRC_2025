package frc.robot.subsystems.intake.algae;

import org.littletonrobotics.junction.AutoLog;

public interface AlgaeIntakeIO {
  @AutoLog
  public static class AlgaeIntakeIOInputs {
    public boolean connected = false;
    public double position = 0.0;
    public double velocity = 0.0;
    public double appliedVolts = 0.0;
    public double currentSupplyAmps = 0.0;
    public double currentStatorAmps = 0.0;
  }

  public void updateInputs(AlgaeIntakeIOInputs inputs);

  /** Run the elevator motor at the specified open loop value. */
  public void setOpenLoop(double output);

  public class AlgaeIntakeIONoop implements AlgaeIntakeIO {
    @Override
    public void updateInputs(AlgaeIntakeIOInputs inputs) {}

    @Override
    public void setOpenLoop(double output) {}
  }
}
