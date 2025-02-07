package frc.robot.subsystems.elevator;

import com.ctre.phoenix6.signals.ForwardLimitTypeValue;
import com.ctre.phoenix6.signals.ReverseLimitTypeValue;

// TODO: Need to know the actual values
public class ElevatorConstants {
  public static final double topLimit = 1.25;
  public static final double bottomLimit = 0;

  public static final double elevatorRotationsPerMeters = 6.74;

  public static final double gearRatio = 36;
  public static final double motorRotationsPerMeter = gearRatio * elevatorRotationsPerMeters;
  public static final double maxHomingCurrent = 10.0;
  public static final double maxCurrentSoft = 25.0;
  public static final double maxCurrent = 30.0;
  public static final double maxCurrentTime = 1.0;
  public static final double maxStatorCurrent = 60.0;
  public static final double homeOpenLoopPower = -0.2 * 12.0;
  public static final int currentLimitMaxCycles = 3;

  public static final int elevatorMotorCanId = 30;

  public static final ForwardLimitTypeValue forwardLimitType = ForwardLimitTypeValue.NormallyOpen;
  public static final ReverseLimitTypeValue reverseLimitType = ReverseLimitTypeValue.NormallyOpen;
}
