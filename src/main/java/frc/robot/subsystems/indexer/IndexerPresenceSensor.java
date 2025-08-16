package frc.robot.subsystems.indexer;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.AnalogInput;

public class IndexerPresenceSensor {
  private final AnalogInput input = new AnalogInput(IndexerConstants.presenceSensorPort);

  private boolean connected = false;
  public boolean coralPresent = false;
  public Voltage coralPresenceSensorVoltage = Volts.of(0);

  public void updateInputs() {
    double voltage = input.getVoltage();

    connected = voltage > IndexerConstants.presenceSensorConnectedThreshold.in(Volts);
    coralPresent = voltage > IndexerConstants.presenceSensorHighThreshold.in(Volts);
    coralPresenceSensorVoltage = Volts.of(voltage);
  }
}
