package frc.robot.subsystems.intake.end_effector;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.AngularAccelerationUnit;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Velocity;

/** This file exports all the constants related to the end effector subsystem */
public class EndEffectorConstants {
  // Rotation range limits
  public static final Angle climbTopLimit =
      Degrees.of(0); // new climber means this limit should be ee vertical
  public static final Angle topLimit = Degrees.of(19);
  public static final Angle topLimitCollision = Radians.of(-0.2);
  public static final Angle bottomLimit = Radians.of(-1.152);
  public static final Angle positionOffset = Radians.of(-1);

  public static final Angle closedLoopSetpointTolerance = Degrees.of(3.0);

  // Simulation constants
  // todo: what is the difference with the FOC version?
  public static final DCMotor endEffectorMotorGearBox = DCMotor.getFalcon500(1);
  public static final Distance endEffectorLength = Feet.of(1.0);

  // Motion profiling constants
  // fixme: Find a better way to repersent jerk
  public static final Velocity<AngularAccelerationUnit> jerkLimit =
      RadiansPerSecondPerSecond.of(40.0).per(Second);
  public static final AngularAcceleration accelerationLimit = RadiansPerSecondPerSecond.of(10);
  public static final AngularVelocity velocityLimit = RadiansPerSecond.of(5);

  // Sysid Constants
  public static final double kP = 6.0; // Correction proportional to error
  public static final double kI = 1.0; // Correction proportional to the sum of all error
  public static final double kD = 0.0; // Correction proportional to change in error
  public static final double kS = 0.14243; // Feedforward proportional to static friction
  public static final double kV = 2.599; // Feedforward proportional to velocity
  public static final double kA = 0.043695; // Feedforward proportional to acceleration
  public static final double kG = 0.16871; // Feedforward proportional to gravity

  // Rotation reduction constants
  public static final double gearRatio = 36.0 / 20.0 * 84.0;

  // Current limits
  public static final Current maxCurrentSoft = Amps.of(25.0); // When to log high current
  public static final int currentLimitSoftMaxCycles =
      3; // Cycles above the soft current limit before logging
  public static final Current maxCurrent = Amps.of(30.0); // Battery motor controller current limit
  public static final Time maxCurrentTime =
      Seconds.of(0.5); // Time above the battery current limit until reducing
  // limit
  public static final Current maxStatorCurrent =
      Amps.of(60.0); // Max motor stator current (motor runs at lower
  // voltage
  // when not at full speed so this is always at least the
  // battery current)

  // CAN Ids
  public static final int endEffectorMotorCanId = 20;
  public static final int endEffectorCanCoderCanId = 21;
}
