package frc.robot.subsystems.drive;

public class SparkConstants {
  // Drive PID configuration
  public static final double driveKp = 0.0;
  public static final double driveKd = 0.0;
  public static final double driveKs = 0.19415;
  public static final double driveKv = 0.12069;
  public static final double driveSimP = 0.236;
  public static final double driveSimD = 0.0;
  public static final double driveSimKs = 0.0343;
  public static final double driveSimKv = 0.1695;

  // Turn PID configuration
  public static final double turnKp = 2.5;
  public static final double turnKd = 0.0;
  public static final double turnSimP = 8.0;
  public static final double turnSimD = 0.0;
  public static final double turnPIDMinInput = 0; // Radians
  public static final double turnPIDMaxInput = 2 * Math.PI; // Radians
}
