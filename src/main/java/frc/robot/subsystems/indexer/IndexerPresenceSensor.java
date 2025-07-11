package frc.robot.subsystems.indexer;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.AnalogInput;

public class IndexerPresenceSensor {
  // private static IndexerPresenceSensor instance;
  private final AnalogInput input = new AnalogInput(IndexerConstants.presenceSensorPort);

  private boolean connected = false;
  public boolean coralPresent = false;
  public Voltage coralPresenceSensorVoltage = Volts.of(0);

  // private IndexerPresenceSensor() {
  //   input = new AnalogInput(IndexerConstants.presenceSensorPort);
  // }

  // public static IndexerPresenceSensor getInstance() {
  //   if (instance == null) {
  //     instance = new IndexerPresenceSensor();
  //   }
  //   return instance;
  // }

  public void updateInputs(IndexerPresenceSensor presenceSensor) {
    double voltage = input.getVoltage();

    presenceSensor.connected =
        voltage > IndexerConstants.presenceSensorConnectedThreshold.in(Volts);
    presenceSensor.coralPresent = voltage > IndexerConstants.presenceSensorHighThreshold.in(Volts);
    presenceSensor.coralPresenceSensorVoltage = Volts.of(voltage);

    this.connected = presenceSensor.connected;
    this.coralPresent = presenceSensor.coralPresent;
    this.coralPresenceSensorVoltage = presenceSensor.coralPresenceSensorVoltage;
  }
}
