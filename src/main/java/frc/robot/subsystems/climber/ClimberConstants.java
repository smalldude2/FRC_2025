package frc.robot.subsystems.climber;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;

/** This file exports all the constants related to the climber subsystem */
public class ClimberConstants {
  public static final Voltage extend = Volts.of(0.6 * 12.0);
  public static final Voltage retract = Volts.of(-0.6 * 12.0);
  // Rotation range limits
  public static final Angle climbPosition = Radians.of(10.3);

  // Rotation reduction constants
  public static final double gearRatio = 100;
  public static final double countsPerRev = 4 * 1024 * gearRatio;
  public static final Angle positionTolerance = Degrees.of(3);
  public static final Angle integralZone = Degrees.of(50);
  public static final AngularVelocity velocityTolerance = DegreesPerSecond.of(3);

  public static final double kP = 3.5; // Correction proportional to error
  public static final double kI = 0.04; // Correction proportional to the sum of all error
  public static final double kD = 0.0; // Correction proportional to change in error
  public static final double kS = 0.0; // Feedforward proportional to static friction
  public static final double kV = 0.0; // Feedforward proportional to velocity
  public static final double kA = 0.0; // Feedforward proportional to acceleration

  // Current limits
  public static final Current softCurrentLimit = Amps.of(25.0);
  public static final int softCurrentLimitMaxCycles = 5;
  public static final Current maxCurrent = Amps.of(30.0); // Battery motor controller current limit
  public static final Time maxCurrentTime =
      Seconds.of(0.5); // Time above the that will result in reducing the output
  // power
  public static final Current maxStatorCurrent =
      Amps.of(60.0); // Max motor stator current (motor runs at lower voltage
  // when not at full speed so this is always at least the
  // battery current)
  // CAN Ids

  public static final int climberCanId = 3;
  public static final int servoChannel = 0;

  // PWM pulse widths for the servo controlling the ratchet
  public static final int ratchetLocked = 1300;
  public static final int ratchetUnlocked = 1700;
}
