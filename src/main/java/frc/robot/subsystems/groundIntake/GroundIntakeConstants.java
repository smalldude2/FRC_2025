package frc.robot.subsystems.groundIntake;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;

public class GroundIntakeConstants {

  // Intake Speeds
  public static final double INTAKE_POWER = -0.8;
  public static final double EJECT_POWER = 0.8;

  public static final double HOME_SPEED = -0.15;
  public static final double EXTEND_SPEED = 0.2;

  // Constants for coral presence sensor
  public static final int CORAL_PRESENCE_SENSOR_PORT = 0;
  public static final Voltage CORAL_PRESENCE_SENSOR_HIGH_THRESHOLD = Volts.of(2.0);
  public static final Voltage CORAL_PRESENCE_SENSOR_CONNECTED_THRESHOLD = Volts.of(0.5);

  // Current limits
  public static final Current MAX_CURRENT = Amp.of(30.0);
  public static final Time MAX_CURRENT_TIME = Second.of(1.0);
  public static final Current MAX_STATOR_CURRENT = Amp.of(60);

  // Current to stop threshold
  public static final Current FULLY_IN_CURRENT = Amp.of(5.0);
  public static final int FULLY_IN_CURRENT_LIMIT_MAX_CYCLES = 3;

  // CAN IDs
  public static final int DRIVE_MOTOR_CANID = 20;
  public static final int TILT_MOTOR_CANID = 21;

  // Inversion Settings
  public static final boolean DRIVE_MOTOR_INVERTED = false;
  public static final boolean TILT_MOTOR_INVERTED = false;
}
