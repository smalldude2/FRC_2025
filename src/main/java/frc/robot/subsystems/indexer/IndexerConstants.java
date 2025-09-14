package frc.robot.subsystems.indexer;

import static edu.wpi.first.units.Units.Amp;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;

public class IndexerConstants {
  public static final double IndexPower = -0.45; // was -.55
  public static final double EjectIndexPower = .55;
  public static final double EjectPower = 0.55;

  public static final double SlowIndexPower = -0.25;

  // Constants for coral presence sensor (this might need to change)
  public static final int presenceSensorPort = 0;
  public static final Voltage presenceSensorHighThreshold = Volts.of(2);
  public static final Voltage presenceSensorConnectedThreshold = Volts.of(0.1);

  // Current limits
  public static final Current maxCurrent = Amp.of(30.0);
  public static final Time maxCurrentTime = Second.of(1.0);
  public static final Current maxStatorCurrent = Amp.of(60);

  // Current to stop threshold
  public static final Current fullyInCurrent = Amp.of(5.0);
  public static final int fullyInCurrentLimitMaxCycles = 3;

  // CAN IDs
  public static final int IndexMotorCanId = 22;

  // Invert settings
  public static final boolean IndexMotorInverted = false;
}
