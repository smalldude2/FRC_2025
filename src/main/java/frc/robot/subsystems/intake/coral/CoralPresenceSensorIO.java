package frc.robot.subsystems.intake.coral;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Voltage;
import org.littletonrobotics.junction.AutoLog;

/** This interface represents an arbitrary coral presence sensor hardware implementation */
public interface CoralPresenceSensorIO {
  @AutoLog
  public static class PresenceSensorIOInputs {
    public boolean connected = false;

    public boolean coralPresent = false;
    public Voltage coralPresenceSensorVoltage = Volts.zero();
  }

  public void updateInputs(PresenceSensorIOInputs inputs);

  public class CoralPresenceSensorIONoop implements CoralPresenceSensorIO {
    @Override
    public void updateInputs(PresenceSensorIOInputs inputs) {}
  }
}
