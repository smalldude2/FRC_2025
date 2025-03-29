package frc.robot.subsystems.elevator;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.util.OpenLoopIO;
import org.littletonrobotics.junction.AutoLog;

/** This interface repersents an arbitrary elevator hardware implementation */
public interface ElevatorIO extends OpenLoopIO {
  @AutoLog
  public static class ElevatorIOInputs {
    public boolean connected = false;
    public Distance position = Meters.zero();
    public LinearVelocity velocity = MetersPerSecond.zero();
    public Voltage appliedVolts = Volts.zero();
    public Current currentSupplyAmps = Amps.zero();
    public Current currentStatorAmps = Amps.zero();

    public long positionSetpointCounter = 0;

    public boolean forwardLimitSwitch = false;
    public boolean reverseLimitSwitch = false;
  }

  public void updateInputs(ElevatorIOInputs inputs);

  /** Set the elevator motor height setpoint. */
  public void setHeight(Distance dist);

  /** Run the elevator motor's home position. */
  public void setHome();

  public class ElevatorIONoop implements ElevatorIO {
    @Override
    public void updateInputs(ElevatorIOInputs inputs) {}

    @Override
    public void setHeight(Distance dist) {}

    @Override
    public void setOpenLoop(Voltage output) {}

    @Override
    public void setHome() {}
  }
}
