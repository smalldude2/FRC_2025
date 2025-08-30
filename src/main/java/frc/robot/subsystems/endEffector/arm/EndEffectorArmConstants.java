package frc.robot.subsystems.endEffector.arm;

public class EndEffectorArmConstants {

  // CAN ID
  public static final int effectorTiltMotorCanId = 31;

  // Limit switch port
  public static final int limitSwitchPort = 1;

  // Gear Ratio
  public static final int tiltGearRatio = 115;

  // PID values
  public static final double tiltP = 3;
  public static final double tiltI = 0.3;
  public static final double tiltD = 0.1;
  public static final double tiltV = 0.12;

  // Inversion Settings
  public static final boolean effectorTiltMotorInverted = false;

  // 3 degrees, please switch to measure api again :(
  public static final double homeTolerance = 2;
  public static final double movementTolerance = 2;
}
