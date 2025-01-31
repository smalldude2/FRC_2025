package frc.robot.subsystems.elevator;

import com.ctre.phoenix6.signals.ForwardLimitTypeValue;
import com.ctre.phoenix6.signals.ReverseLimitTypeValue;

public class ElevatorConstants {
  // TODO: Need to know the actual values

  // output rotations per meter
  public static final double elevatorRotationsPerMeter = 36.0;
  public static final double maxHomingCurrent = 10.0;
  public static final double maxCurrentSoft = 25.0;
  public static final double maxCurrent = 30.0;
  public static final double maxCurrentTime = 1.0;
  public static final double maxStatorCurrent = 60.0;
  public static final double homeOpenLoopPower = -0.1 * 12.0;
  public static final int currentLimitMaxCycles = 3;

  public static final int elevatorMotorCanId = 30;

  public static final ForwardLimitTypeValue forwardLimitType = ForwardLimitTypeValue.NormallyOpen;
  public static final ReverseLimitTypeValue reverseLimitType = ReverseLimitTypeValue.NormallyOpen;
}
