package frc.robot.subsystems.intake.algae;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.util.OpenLoopIO;
import org.littletonrobotics.junction.AutoLog;

/** This interface repersents an arbitrary algae intake hardware implementation */
public interface AlgaeIntakeIO extends OpenLoopIO {
  @AutoLog
  public static class AlgaeIntakeIOInputs {
    public boolean connected = false;
    public Angle position = Radian.zero();
    public AngularVelocity velocity = RadiansPerSecond.zero();
    public Voltage appliedVolts = Volt.zero();
    public Current currentSupplyAmps = Amp.zero();
    public Current currentStatorAmps = Amp.zero();
  }

  public void updateInputs(AlgaeIntakeIOInputs inputs);

  public class AlgaeIntakeIONoop implements AlgaeIntakeIO {
    @Override
    public void updateInputs(AlgaeIntakeIOInputs inputs) {}

    @Override
    public void setOpenLoop(Voltage output) {}
  }
}
