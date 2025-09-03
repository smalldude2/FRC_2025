package frc.robot.subsystems.siblingClimber;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;

public class SiblingClimberConstants {
  public static final double INTAKE_POWER = 0.3;
  public static final double EJECT_POWER = -0.3;

  public static final double TILT_BACK = -0.3;
  public static final double TILT_FORWARD = 0.3;

  // Current limits
  public static final Current MAX_CURRENT = Amp.of(30.0);
  public static final Time MAX_CURRENT_TIME = Second.of(1.0);
  public static final Current MAX_STATOR_CURRENT = Amp.of(60);

  // Current to stop threshold
  public static final Current FULLY_IN_CURRENT = Amp.of(5.0);
  public static final int FULLY_IN_CURRENT_LIMIT_MAX_CYCLES = 3;

  // CAN IDs
  public static final int INTAKE_MOTOR_CANID = 40;
  public static final int TILT_MOTOR_CANID = 41;

  // Inversion Settings
  public static final boolean DRIVE_MOTOR_INVERTED = false;
  public static final boolean TILT_MOTOR_INVERTED = false;

  // Presence Sensor Constants
  public static final int PRESENCE_SENSOR_PORT = 2;
  public static final Voltage PRESENCE_SENSOR_HIGH_THRESHOLD = Volts.of(2);
  public static final Voltage PRESENCE_SENSOR_CONNECTED_THRESHOLD = Volts.of(0.1);

  // Absolute Encoder Constants
  public static final double ABSOLUTE_ENCODER_TICKS = 0;
  public static final double MOTOR_TICKS = 0;
  public static final double MOTOR_TO_ENCODER_RATIO = 188.7101211;
  public static final double ENCODER_TARGET_TOLERANCE = 0.015;
}
