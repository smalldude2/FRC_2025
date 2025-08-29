package frc.robot.subsystems.siblingElevator;

public class SiblingElevatorConstants {

  // CAN ID
  public static final int elevatorMotorCanId = 30;

  // Speed settings
  public static final double HomingSpeed = -0.3;
  public static final double ReverseSpeed = 0.1;

  // Limit switch port
  public static final int limitSwitchPort = 0;

  // Inversion Settings
  public static final boolean elevatorMotorInverted = false;

  // Conversion stuff
  private static final double elevatorOffset = 4.258;
  private static final double gearRatio = 15;

  public static final double revToInch = elevatorOffset / gearRatio;

  // PID values
  public static final double tiltP = 0.5;
  public static final double tiltI = 0.0;
  public static final double tiltD = 0.0;
  public static final double tiltV = 0.12;
}
