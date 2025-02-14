package frc.robot.subsystems.intake.coral;

import edu.wpi.first.units.measure.Voltage;
import frc.robot.util.OpenLoopIO;
import org.littletonrobotics.junction.AutoLog;

/** This interface repersents an arbitrary coral intake hardware implementation */
public interface CoralIntakeIO extends OpenLoopIO {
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

  public class CoralIntakeIONoop implements CoralIntakeIO {
    @Override
    public void updateInputs(CoralIntakeIOInputs inputs) {}

    @Override
    public void setOpenLoop(Voltage output) {}
  }
}
