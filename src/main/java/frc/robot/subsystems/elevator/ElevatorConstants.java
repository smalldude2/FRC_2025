package frc.robot.subsystems.elevator;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.signals.ForwardLimitTypeValue;
import com.ctre.phoenix6.signals.ReverseLimitTypeValue;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;

// TODO: Need to know the actual values
public class ElevatorConstants {
  // Movement range limits
  public static final Distance topLimit = Meters.of(1.25);
  public static final Distance bottomLimit = Meters.of(0.0);

  public static final Distance closedLoopSetpointTolerance = Centimeters.of(1.0);

  // Rotation reduction constants
  public static final double elevatorRotationsPerMeters = 6.74;
  public static final double gearRatio = 36;
  public static final double motorRotationsPerMeter = gearRatio * elevatorRotationsPerMeters;

  // Current limits
  public static final Current maxHomingCurrent = Amps.of(10.0);
  public static final Current maxCurrentSoft = Amps.of(25.0);
  public static final Current maxCurrent = Amps.of(30.0);
  public static final Time maxCurrentTime = Seconds.of(0.5);
  public static final Current maxStatorCurrent = Amps.of(60.0);
  public static final Voltage homeOpenLoopPower = Volts.of(-0.2 * 12.0);
  public static final int currentLimitMaxCycles = 3;

  // CAN Ids
  public static final int elevatorMotorCanId = 30;

  // Limit switch types
  public static final ForwardLimitTypeValue forwardLimitType = ForwardLimitTypeValue.NormallyOpen;
  public static final ReverseLimitTypeValue reverseLimitType = ReverseLimitTypeValue.NormallyOpen;
}
