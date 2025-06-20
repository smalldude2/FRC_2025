package frc.robot.subsystems.groundIntake;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;

public class GroundIntakeConstants {
  public static final double IntakePower = -0.5;
  public static final double EjectPower = 0.5;

  public static final double tiltBack = -0.3;
  public static final double tiltForward = 0.3;

  // public static final Mult<VoltageUnit, TimeUnit> coralOutThreshold =
  // Volts.of(7.2).times(Seconds.of(0.5));

  // Constants for coral presence sensor
  public static final int coralPresenceSensorPort = 0;
  public static final Voltage coralPresenceSensorHighThreshold = Volts.of(2.0);
  public static final Voltage coralPresenceSensorConnectedThreshold = Volts.of(0.5);

  // Current limits
  public static final Current maxCurrent = Amp.of(30.0);
  public static final Time maxCurrentTime = Second.of(1.0);
  public static final Current maxStatorCurrent = Amp.of(60);

  // Current to stop threshold
  public static final Current fullyInCurrent = Amp.of(5.0);
  public static final int fullyInCurrentLimitMaxCycles = 3;

  // CAN IDs
  public static final int driveMotorCanId = 20;
  public static final int tiltMotorCanId = 21;

  // Inversion Settings
  public static final boolean driveMotorInverted = false;
  public static final boolean tiltMotorInverted = false;
}
