package frc.robot.subsystems.intake.end_effector;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;

// TODO: Need to know the actual values
public class EndEffectorConstants {
  public static final Angle topLimit = Units.Degrees.of(90.0);
  public static final Angle bottomLimit = Units.Degrees.of(0.0);

  public static final double gearRatio = 100;
  public static final double maxCurrentSoft = 25.0;
  public static final double maxCurrent = 30.0;
  public static final double maxCurrentTime = 0.5;
  public static final double maxStatorCurrent = 60.0;
  public static final int currentLimitMaxCycles = 3;

  public static final int endEffectorMotorCanId = 20;
  public static final int endEffectorCanCoderCanId = 21;
}
