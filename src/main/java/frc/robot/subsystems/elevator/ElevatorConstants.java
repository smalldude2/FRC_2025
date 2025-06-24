package frc.robot.subsystems.elevator;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.signals.ForwardLimitTypeValue;
import com.ctre.phoenix6.signals.ReverseLimitTypeValue;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.LinearAccelerationUnit;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Velocity;
import edu.wpi.first.units.measure.Voltage;

// todo: Need to know the actual values
public class ElevatorConstants {
  // Movement range limits
  public static final Distance topLimit = Meters.of(1.25);
  public static final Distance bottomLimit = Centimeters.of(-1.0);

  public static final Distance closedLoopSetpointTolerance = Centimeters.of(2.0);

  // Simulation constants
  // todo: what is the difference with the FOC version?
  public static final DCMotor elevatorMotorGearBox = DCMotor.getFalcon500(1);

  // Motion profiling constants
  // fixme: Find a better way to repersent jerk
  public static final Velocity<LinearAccelerationUnit> jerkLimit =
      MetersPerSecondPerSecond.of(12.5).per(Second);
  public static final LinearAcceleration accelerationLimit = MetersPerSecondPerSecond.of(3);
  public static final LinearVelocity velocityLimit = MetersPerSecond.of(1.1);

  // Sysid Constants
  public static final double kP = 20;
  public static final double kI = 10;
  public static final double kD = 0.0;
  public static final double kS = 0.01;
  public static final double kV = 9.5124;
  public static final double kA = 0.18605;
  public static final double kG = 0.32567;

  // Rotation reduction constants
  // fixme: incorrect ratio 42inch goes 45 inch 7.45;
  public static final double elevatorRotationsPerMeters = 6.95;
  public static final double gearRatio = 16.0 / 24.0 * 18.0;
  public static final double motorRotationsPerMeter = gearRatio * elevatorRotationsPerMeters;

  // Current limits
  public static final Current maxHomingCurrent = Amps.of(10.0);
  public static final Current maxCurrentSoft = Amps.of(35.0);
  public static final Current maxCurrent = Amps.of(40.0);
  public static final Time maxCurrentTime = Seconds.of(0.5);
  public static final Current maxStatorCurrent = Amps.of(60.0);
  public static final Voltage homeOpenLoopPowerDown = Volts.of(-0.2 * 12.0);
  public static final Voltage homeOpenLoopPowerUp = Volts.of(0.1 * 12.0);
  public static final int currentLimitMaxCycles = 3;

  // CAN Ids
  public static final int elevatorMotorCanId = 30;

  // Limit switch types
  public static final ForwardLimitTypeValue forwardLimitType = ForwardLimitTypeValue.NormallyOpen;
  public static final ReverseLimitTypeValue reverseLimitType = ReverseLimitTypeValue.NormallyOpen;
}
