package frc.robot.subsystems.intake.algae;

import edu.wpi.first.units.measure.Voltage;
import frc.robot.util.OpenLoopIO;
import org.littletonrobotics.junction.AutoLog;

/** This interface repersents an arbitrary algae intake hardware implementation */
public interface AlgaeIntakeIO extends OpenLoopIO {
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

  public class AlgaeIntakeIONoop implements AlgaeIntakeIO {
    @Override
    public void updateInputs(AlgaeIntakeIOInputs inputs) {}

    @Override
    public void setOpenLoop(Voltage output) {}
  }
}
