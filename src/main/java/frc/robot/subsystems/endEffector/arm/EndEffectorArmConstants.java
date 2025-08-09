package frc.robot.subsystems.endEffector.arm;

public class EndEffectorArmConstants {

  // CAN ID
  public static final int effectorTiltMotorCanId = 31;

  // Limit switch port
  public static final int limitSwitchPort = 1;

  // Gear Ratio
  public static final int tiltGearRatio = 23;

  // PID values
  public static final double tiltP = 0.5;
  public static final double tiltI = 0.0;
  public static final double tiltD = 0.0;
  public static final double tiltV = 0.12;

  // Inversion Settings
  public static final boolean effectorTiltMotorInverted = false;

  // 3 degrees, please switch to measure api again :(
  public static final double homeTolerance = 0.2;
}
