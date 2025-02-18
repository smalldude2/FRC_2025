package frc.robot.subsystems.climber;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.util.OpenLoopIO;
import org.littletonrobotics.junction.AutoLog;

/** This interface repersents an arbitrary end effector hardware implementation */
public interface ClimberIO extends OpenLoopIO {
  @AutoLog
  public static class ClimberIOInputs {
    public boolean connected = false;
    public Voltage appliedVolts = Volts.zero();
    public Current currentSupplyAmps = Amps.zero();
    public Current currentStatorAmps = Amps.zero();
    public boolean forwardLimitSwitch = false;
    public boolean reverseLimitSwitch = false;
  }

  public void updateInputs(ClimberIOInputs inputs);

  /** Set the end effector motor height setpoint. */
  public void setPosition(Distance distance);

  public class ClimberIONoop implements ClimberIO {
    @Override
    public void updateInputs(ClimberIOInputs inputs) {}

    @Override
    public void setPosition(Distance distance) {}

    @Override
    public void setOpenLoop(Voltage output) {}
  }
}
