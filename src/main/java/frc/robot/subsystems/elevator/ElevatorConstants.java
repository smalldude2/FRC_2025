package frc.robot.subsystems.elevator;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.signals.ForwardLimitTypeValue;
import com.ctre.phoenix6.signals.ReverseLimitTypeValue;
import edu.wpi.first.units.measure.Voltage;

// TODO: Need to know the actual values
public class ElevatorConstants {
  // Movement range limits
  public static final double topLimit = 1.25;
  public static final double bottomLimit = 0.0;

  // Rotation reduction constants
  public static final double elevatorRotationsPerMeters = 6.74;
  public static final double gearRatio = 36;
  public static final double motorRotationsPerMeter = gearRatio * elevatorRotationsPerMeters;

  // Current limits
  public static final double maxHomingCurrent = 10.0;
  public static final double maxCurrentSoft = 25.0;
  public static final double maxCurrent = 30.0;
  public static final double maxCurrentTime = 0.5;
  public static final double maxStatorCurrent = 60.0;
  public static final Voltage homeOpenLoopPower = Volts.of(-0.2 * 12.0);
  public static final int currentLimitMaxCycles = 3;

  // CAN Ids
  public static final int elevatorMotorCanId = 30;

  // Limit switch types
  public static final ForwardLimitTypeValue forwardLimitType = ForwardLimitTypeValue.NormallyOpen;
  public static final ReverseLimitTypeValue reverseLimitType = ReverseLimitTypeValue.NormallyOpen;
}
