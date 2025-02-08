package frc.robot.subsystems.intake.end_effector;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import org.littletonrobotics.junction.AutoLog;

public interface EndEffectorIO {
  @AutoLog
  public static class EndEffectorIOInputs {
    public boolean connected = false;
    public Angle position = Units.Radians.zero();
    public AngularVelocity velocity = Units.RadiansPerSecond.zero();
    public double appliedVolts = 0.0;
    public double currentSupplyAmps = 0.0;
    public double currentStatorAmps = 0.0;
  }

  public void updateInputs(EndEffectorIOInputs inputs);

  /** Set the end effector motor height setpoint. */
  public void setAngle(Angle angle);

  /** Run the end effector motor at the specified open loop value. */
  public void setOpenLoop(double output);

  public class EndEffectorIONoop implements EndEffectorIO {
    @Override
    public void updateInputs(EndEffectorIOInputs inputs) {}

    @Override
    public void setAngle(Angle angle) {}

    @Override
    public void setOpenLoop(double output) {}
  }
}
