package frc.robot.subsystems.intake.end_effector;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.util.OpenLoopIO;
import org.littletonrobotics.junction.AutoLog;

/** This interface repersents an arbitrary end effector hardware implementation */
public interface EndEffectorIO extends OpenLoopIO {
  @AutoLog
  public static class EndEffectorIOInputs {
    public boolean connected = false;
    public Angle position = Radians.zero();
    public Angle positionMotorDirect = Radians.zero();
    public Angle positionMotorAdjusted = Radians.zero();
    public Angle positionCancoderDirect = Radians.zero();
    public Angle positionCancoderAdjusted = Radians.zero();
    public AngularVelocity velocity = RadiansPerSecond.zero();
    public AngularVelocity velocityInternalEncoder = RadiansPerSecond.zero();
    public AngularVelocity velocityCancoderDirect = RadiansPerSecond.zero();
    public Voltage appliedVolts = Volts.zero();
    public Current currentSupplyAmps = Amps.zero();
    public Current currentStatorAmps = Amps.zero();

    public long positionSetpointCounter = 0;
  }

  public void updateInputs(EndEffectorIOInputs inputs);

  /** Set the end effector motor height setpoint. */
  public void setAngle(Angle angle);

  public class EndEffectorIONoop implements EndEffectorIO {
    @Override
    public void updateInputs(EndEffectorIOInputs inputs) {}

    @Override
    public void setAngle(Angle angle) {}

    @Override
    public void setOpenLoop(Voltage output) {}
  }
}
