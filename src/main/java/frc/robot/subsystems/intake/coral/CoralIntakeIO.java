package frc.robot.subsystems.intake.coral;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.util.OpenLoopIO;
import org.littletonrobotics.junction.AutoLog;

/** This interface repersents an arbitrary coral intake hardware implementation */
public interface CoralIntakeIO extends OpenLoopIO {
  @AutoLog
  public static class CoralIntakeIOInputs {
    public boolean connected = false;
    public Angle position = Radian.zero();
    // TODO: Is this the best place to report this?
    public double lastPositionSetpoint = 0.0;
    public AngularVelocity velocity = RadiansPerSecond.zero();
    public Voltage appliedVolts = Volt.zero();
    public Current currentSupplyAmps = Amp.zero();
    public Current currentStatorAmps = Amp.zero();
  }

  public void updateInputs(CoralIntakeIOInputs inputs);

  public void advanceBy(Distance len);

  public class CoralIntakeIONoop implements CoralIntakeIO {
    @Override
    public void updateInputs(CoralIntakeIOInputs inputs) {}

    @Override
    public void setOpenLoop(Voltage output) {}

    @Override
    public void advanceBy(Distance len) {}
  }
}
