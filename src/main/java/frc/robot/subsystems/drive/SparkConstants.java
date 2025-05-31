package frc.robot.subsystems.drive;

public class SparkConstants {
  // Drive encoder configuration
  public static final double driveEncoderPositionFactor =
      2 * Math.PI / DriveConstants.driveMotorReduction;
  public static final double driveEncoderVelocityFactor =
      (2 * Math.PI) / 60.0 / DriveConstants.driveMotorReduction;

  // Drive PID configuration
  public static final double driveKp = 0.0;
  public static final double driveKd = 0.0;
  public static final double driveKs = 0.19415;
  public static final double driveKv = 0.12069;
  public static final double driveSimP = 0.236;
  public static final double driveSimD = 0.0;
  public static final double driveSimKs = 0.0343;
  public static final double driveSimKv = 0.1695;

  // Turn encoder configuration
  public static final double turnEncoderPositionFactor =
      2 * Math.PI / DriveConstants.turnMotorReduction;
  public static final double turnEncoderVelocityFactor =
      (2 * Math.PI) / 60.0 / DriveConstants.turnMotorReduction;

  // Turn PID configuration
  public static final double turnKp = 2.5;
  public static final double turnKd = 0.0;
  public static final double turnSimP = 8.0;
  public static final double turnSimD = 0.0;
  public static final double turnPIDMinInput = 0; // Radians
  public static final double turnPIDMaxInput = 2 * Math.PI; // Radians
}
