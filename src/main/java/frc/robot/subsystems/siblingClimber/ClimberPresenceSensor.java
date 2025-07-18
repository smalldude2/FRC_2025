package frc.robot.subsystems.siblingClimber;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.AnalogInput;

public class ClimberPresenceSensor {

  private static ClimberPresenceSensor instance;
  private final AnalogInput input;

  public ClimberPresenceSensor() {
    input = new AnalogInput(SiblingClimberConstants.presenceSensorPort);
  }

  private boolean connected = false;
  public boolean cagePresent = false;
  public Voltage climberPresenceSensorVoltage = Volts.of(0);

  public static ClimberPresenceSensor getInstance() {
    if (instance == null) {
      instance = new ClimberPresenceSensor();
    }
    return instance;
  }

  public void updateInputs(ClimberPresenceSensor presenceSensor) {
    double voltage = input.getVoltage();

    presenceSensor.connected =
        voltage > SiblingClimberConstants.presenceSensorConnectedThreshold.in(Volts);
    presenceSensor.cagePresent =
        voltage > SiblingClimberConstants.presenceSensorHighThreshold.in(Volts);
    presenceSensor.climberPresenceSensorVoltage = Volts.of(voltage);

    this.connected = presenceSensor.connected;
    this.cagePresent = presenceSensor.cagePresent;
    this.climberPresenceSensorVoltage = presenceSensor.climberPresenceSensorVoltage;
  }
}
