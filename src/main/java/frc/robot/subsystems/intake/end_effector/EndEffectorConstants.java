package frc.robot.subsystems.intake.end_effector;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Angle;

/** This file exports all the constants related to the end effector subsystem */
public class EndEffectorConstants {
  // Rotation range limits
  public static final Angle topLimit = Degrees.of(115.0);
  public static final Angle bottomLimit = Degrees.of(-20.0);

  public static final Angle closedLoopSetpointTolerance = Degrees.of(3.0);

  // Rotation reduction constants
  public static final double gearRatio = 100.0 / 16.0 * 60.0;

  // Current limits
  public static final double maxCurrentSoft = 25.0; // When to log high current
  public static final int currentLimitSoftMaxCycles =
      3; // Cycles above the soft current limit before logging
  public static final double maxCurrent = 30.0; // Battery motor controller current limit
  public static final double maxCurrentTime =
      0.5; // Time above the battery current limit until reducing limit
  public static final double maxStatorCurrent =
      60.0; // Max motor stator current (motor runs at lower voltage when
  // not
  // at full speed so this is always at least the battery current)

  // CAN Ids
  public static final int endEffectorMotorCanId = 20;
  public static final int endEffectorCanCoderCanId = 21;
}
