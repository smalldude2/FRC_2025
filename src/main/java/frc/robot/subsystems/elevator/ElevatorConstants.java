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

// TODO: Need to know the actual values
public class ElevatorConstants {
  // Movement range limits
  public static final Distance topLimit = Meters.of(1.25);
  public static final Distance bottomLimit = Meters.of(0.0);

  public static final Distance closedLoopSetpointTolerance = Centimeters.of(2.0);

  // Simulation constants
  // TODO: what is the difference with the FOC version?
  public static final DCMotor elevatorMotorGearBox = DCMotor.getFalcon500(1);

  // Motion profiling constants
  // FIXME: Find a better way to repersent jerk
  public static final Velocity<LinearAccelerationUnit> jerkLimit =
      MetersPerSecondPerSecond.of(12.5).per(Second);
  public static final LinearAcceleration accelerationLimit = MetersPerSecondPerSecond.of(3.125);
  public static final LinearVelocity velocityLimit = MetersPerSecond.of(0.5);

  // Sysid Constants
  public static final double kP = 22.437;
  public static final double kI = 0.0;
  public static final double kD = 0.0;
  public static final double kS = 0.084147;
  public static final double kV = 20.734;
  public static final double kA = 0.22083;
  public static final double kG = 0.19453;

  // Rotation reduction constants
  // FIXME: incorrect ratio 42inch goes 45 inch 7.45;
  public static final double elevatorRotationsPerMeters = 6.95;
  public static final double gearRatio = 36.0 / 24.0 * 18.0;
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
