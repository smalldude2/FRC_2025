package frc.robot.subsystems.intake.coral;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.wpilibj.AnalogInput;

public class CoralPresenceSensorIOAnalogue implements CoralPresenceSensorIO {
  private final AnalogInput input = new AnalogInput(CoralIntakeConstants.coralPresenceSensorPort);

  @Override
  public void updateInputs(PresenceSensorIOInputs inputs) {
    double voltage = input.getVoltage();

    inputs.connected =
        voltage > CoralIntakeConstants.coralPresenceSensorConnectedThreshold.in(Volts);
    inputs.coralPresent = voltage > CoralIntakeConstants.coralPresenceSensorHighThreshold.in(Volts);
    inputs.coralPresenceSensorVoltage = Volts.of(voltage);
  }
}
