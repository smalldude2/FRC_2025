package frc.robot.subsystems.climber;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.util.OpenLoopIO;
import org.littletonrobotics.junction.AutoLog;

/**
 * This interface repersents an arbitrary end effector hardware implementation
 */
public interface ClimberIO extends OpenLoopIO {
  @AutoLog
  public static class ClimberIOInputs {
    public boolean connected = false;
    public double position = 0.0;
    public double velocity = 0.0;
    public double appliedVolts = 0.0;
    public double currentSupplyAmps = 0.0;
    public double currentStatorAmps = 0.0;
    public boolean forwardLimitSwitch = false;
    public boolean reverseLimitSwitch = false;
  }

  public void updateInputs(ClimberIOInputs inputs);

  /** Set the end effector motor height setpoint. */
  public void setPosition(Distance distance);

  public class ClimberIONoop implements ClimberIO {
    @Override
    public void updateInputs(ClimberIOInputs inputs) {
    }

    @Override
    public void setPosition(Distance distance) {
    }

    @Override
    public void setOpenLoop(Voltage output) {
    }
  }
}
