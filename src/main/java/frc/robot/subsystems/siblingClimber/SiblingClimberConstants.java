package frc.robot.subsystems.siblingClimber;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;

public class SiblingClimberConstants {
  public static final double IntakePower = 0.3;
  public static final double EjectPower = -0.3;

  public static final double tiltBack = -0.1;
  public static final double tiltForward = 0.1;

  // Current limits
  public static final Current maxCurrent = Amp.of(30.0);
  public static final Time maxCurrentTime = Second.of(1.0);
  public static final Current maxStatorCurrent = Amp.of(60);

  // Current to stop threshold
  public static final Current fullyInCurrent = Amp.of(5.0);
  public static final int fullyInCurrentLimitMaxCycles = 3;

  // CAN IDs
  public static final int intakeMotorCanID = 40;
  public static final int tiltMotorCanID = 41;

  // Inversion Settings
  public static final boolean driveMotorInverted = false;
  public static final boolean tiltMotorInverted = false;

  // Limit switch
  // public static final int limitSwitchPort = 3; // Change later if used

  // Presence Sensor Constants
  public static final int presenceSensorPort = 2;
  public static final Voltage presenceSensorHighThreshold = Volts.of(2);
  public static final Voltage presenceSensorConnectedThreshold = Volts.of(0.1);
}
