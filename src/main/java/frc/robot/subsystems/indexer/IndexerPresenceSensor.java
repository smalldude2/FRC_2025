package frc.robot.subsystems.indexer;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.AnalogInput;

public class IndexerPresenceSensor {
    private final AnalogInput input = new AnalogInput(IndexerConstants.presenceSensorPort);

    private boolean connected;
    public boolean coralPresent;
    public Voltage coralPresenceSensorVoltage;

    public void updateInputs(IndexerPresenceSensor inputs) {
        double voltage = input.getVoltage();

        inputs.connected = voltage > IndexerConstants.presenceSensorConnectedThreshold.in(Volts);
        inputs.coralPresent = voltage > IndexerConstants.presenceSensorHighThreshold.in(Volts);
        inputs.coralPresenceSensorVoltage = Volts.of(voltage);

        this.connected = inputs.connected;
        this.coralPresent = inputs.coralPresent;
        this.coralPresenceSensorVoltage = inputs.coralPresenceSensorVoltage;
    }
}
