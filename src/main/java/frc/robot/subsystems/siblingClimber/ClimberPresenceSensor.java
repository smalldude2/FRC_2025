package frc.robot.subsystems.siblingClimber;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.AnalogInput;

public class ClimberPresenceSensor {
  private final AnalogInput input;

  public ClimberPresenceSensor() {
    input = new AnalogInput(SiblingClimberConstants.presenceSensorPort);
  }

  private boolean connected = false;
  public boolean cagePresent = false;
  public Voltage climberPresenceSensorVoltage = Volts.of(0);

  public void updateInputs() {
    double voltage = input.getVoltage();

    connected = voltage > SiblingClimberConstants.presenceSensorConnectedThreshold.in(Volts);
    cagePresent = voltage > SiblingClimberConstants.presenceSensorHighThreshold.in(Volts);
    climberPresenceSensorVoltage = Volts.of(voltage);
  }
}
