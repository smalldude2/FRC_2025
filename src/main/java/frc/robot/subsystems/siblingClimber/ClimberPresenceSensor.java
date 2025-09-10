package frc.robot.subsystems.siblingClimber;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.AnalogInput;

public class ClimberPresenceSensor {
  private final AnalogInput input;

  public ClimberPresenceSensor() {
    input = new AnalogInput(SiblingClimberConstants.PRESENCE_SENSOR_PORT);
  }

  // private boolean connected = false;
  public boolean cagePresent = false;
  public Voltage climberPresenceSensorVoltage = Volts.of(0);

  public void updateInputs() {
    double voltage = input.getVoltage();

    // connected = voltage > SiblingClimberConstants.PRESENCE_SENSOR_CONNECTED_THRESHOLD.in(Volts);
    cagePresent = voltage > SiblingClimberConstants.PRESENCE_SENSOR_HIGH_THRESHOLD.in(Volts);
    climberPresenceSensorVoltage = Volts.of(voltage);
  }
}
