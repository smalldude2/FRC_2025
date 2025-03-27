package frc.robot.subsystems.climber;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.util.OpenLoopIO;
import org.littletonrobotics.junction.AutoLog;

/** This interface repersents an arbitrary climber hardware implementation */
public interface ClimberIO extends OpenLoopIO {
  @AutoLog
  public static class ClimberIOInputs {
    public boolean connected = false;
    public Voltage appliedVolts = Volts.zero();
    public Angle position = Radians.zero();
    public Angle positionCancoder = Radians.zero();
    public Angle lastPositionSetpoint = Radians.zero();
    public AngularVelocity velocity = RadiansPerSecond.zero();
    public AngularVelocity velocityCancoder = RadiansPerSecond.zero();
    public Current currentSupplyAmps = Amps.zero();
    public Current currentStatorAmps = Amps.zero();
    public boolean forwardLimitSwitch = false;
    public boolean reverseLimitSwitch = false;
  }

  public static enum RatchetState {
    Locked,
    Unlocked
  }

  public void updateInputs(ClimberIOInputs inputs);

  /**
   * Sets the position of the servo driving the ratchet
   *
   * @parm unlocked Set to true to allow the motor to move freely
   */
  public void setRatchet(RatchetState state);

  public void goToPosition(Angle pos);

  /** Run the climber motor's home position. */
  public void setHome();

  public class ClimberIONoop implements ClimberIO {
    @Override
    public void updateInputs(ClimberIOInputs inputs) {}

    @Override
    public void setOpenLoop(Voltage output) {}

    @Override
    public void setRatchet(RatchetState state) {}

    @Override
    public void goToPosition(Angle pos) {}

    @Override
    public void setHome() {}
  }
}
