// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Amp;
import static edu.wpi.first.units.Units.Hertz;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Frequency;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Mass;
import edu.wpi.first.units.measure.MomentOfInertia;
import org.ironmaple.simulation.drivesims.COTS;
import org.ironmaple.simulation.drivesims.configs.DriveTrainSimulationConfig;
import org.ironmaple.simulation.drivesims.configs.SwerveModuleSimulationConfig;

public class DriveConstants {
  public static final LinearVelocity maxSpeedMetersPerSec = MetersPerSecond.of(4.0); // Mk4n
  // public static final double maxSpeedMetersPerSec = 4.8; // Mk4i
  public static final double angularSpeedLimitFraction = 0.4;
  public static final Frequency odometryFrequency = Hertz.of(100.0); // Hz
  public static final Distance trackWidth = Inches.of(24.75);
  public static final Distance wheelBase = Inches.of(24.75);
  public static final Distance frameSize = Inches.of(36);
  public static final Distance driveBaseRadius =
      Meters.of(Math.hypot(trackWidth.div(2.0).in(Meters), wheelBase.div(2.0).in(Meters)));
  public static final Translation2d[] moduleTranslations =
      new Translation2d[] {
        new Translation2d(trackWidth.div(2.0).in(Meters), wheelBase.div(2.0).in(Meters)),
        new Translation2d(trackWidth.div(2.0).in(Meters), -wheelBase.div(2.0).in(Meters)),
        new Translation2d(-trackWidth.div(2.0).in(Meters), wheelBase.div(2.0).in(Meters)),
        new Translation2d(-trackWidth.div(2.0).in(Meters), -wheelBase.div(2.0).in(Meters)),
      };

  public static final double slewRateRatioTranslate = 10.5;
  public static final double slewRateRatioAngle = 4 * Math.PI;

  // Reduction, Bigger = Slower
  // The max speed gets divided by this number
  public static final double normalPowerRatio = 1.0;
  public static final double slowPowerRatio = 5.0;

  // TODO: Tune
  public static final boolean useSwerveSetpointGenerator = false;
  public static final AngularVelocity maxSwerveRotationRate = RotationsPerSecond.of(5.0);

  // Zeroed rotation values for each module, see setup instructions
  public static final Rotation2d frontLeftZeroRotation = new Rotation2d(0.0);
  public static final Rotation2d frontRightZeroRotation = new Rotation2d(0.0);
  public static final Rotation2d backLeftZeroRotation = new Rotation2d(0.0);
  public static final Rotation2d backRightZeroRotation = new Rotation2d(0.0);

  // Device CAN IDs
  public static final int pigeonCanId = 10;

  public static final int frontLeftDriveCanId = 1;
  public static final int backLeftDriveCanId = 5;
  public static final int frontRightDriveCanId = 3;
  public static final int backRightDriveCanId = 7;

  public static final int frontLeftTurnCanId = 2;
  public static final int backLeftTurnCanId = 6;
  public static final int frontRightTurnCanId = 4;
  public static final int backRightTurnCanId = 8;

  public static final int frontLeftEncoderCanId = 1;
  public static final int backLeftEncoderCanId = 5;
  public static final int frontRightEncoderCanId = 3;
  public static final int backRightEncoderCanId = 7;

  public static final boolean navxInverted = false;

  // Drive motor configuration
  public static final Current driveMotorCurrentLimit = Amp.of(50);
  public static final Distance wheelRadiusMeters = Inches.of(1.927);
  // public static final double driveMotorReduction = 6.75; // MK4i L2 gear ratio
  public static final double driveMotorReduction = 5.9; // MK4n L2 gear ratio
  public static final DCMotor driveGearbox = DCMotor.getNEO(1);

  // Drive encoder configuration
  public static final double driveEncoderPositionFactor =
      2 * Math.PI / driveMotorReduction; // Rotor Rotations ->
  // Wheel Radians
  public static final double driveEncoderVelocityFactor =
      (2 * Math.PI) / 60.0 / driveMotorReduction; // Rotor RPM ->
  // Wheel Rad/Sec

  public static final double odometryNoiseTranslate = 0.005;
  public static final double odometryNoiseAngle = 0.02;
  public static final double visionNoise = 0.05;

  // Drive PID configuration
  public static final double driveKp = 0.0;
  public static final double driveKd = 0.0;
  public static final double driveKs = 0.19415;
  public static final double driveKv = 0.12069;
  public static final double driveSimP = 0.236;
  public static final double driveSimD = 0.0;
  public static final double driveSimKs = 0.0343;
  public static final double driveSimKv = 0.1695;

  // Turn motor configuration
  public static final boolean turnInverted = true;
  public static final Current turnMotorCurrentLimit = Amp.of(20);
  // public static final double turnMotorReduction = 150.0 / 7.0; // Mk4i
  public static final double turnMotorReduction = 18.75; // Mk4n
  public static final DCMotor turnGearbox = DCMotor.getNEO(1);

  // Turn encoder configuration
  public static final boolean turnEncoderInverted = false;
  // public static final double turnEncoderPositionFactor = 2 * Math.PI; //
  // Rotations -> Radians
  // public static final double turnEncoderVelocityFactor = (2 * Math.PI) / 60.0;
  // // RPM ->
  // Rad/Sec
  public static final double turnEncoderPositionFactor =
      2 * Math.PI / turnMotorReduction; // Rotations -> Radians
  public static final double turnEncoderVelocityFactor =
      (2 * Math.PI) / 60.0 / turnMotorReduction; // RPM -> Rad/Sec

  // Turn PID configuration
  public static final double turnKp = 2.5;
  public static final double turnKd = 0.0;
  public static final double turnSimP = 8.0;
  public static final double turnSimD = 0.0;
  public static final double turnPIDMinInput = 0; // Radians
  public static final double turnPIDMaxInput = 2 * Math.PI; // Radians

  // PathPlanner configuration
  public static final Mass robotMassKg = Pounds.of(135);
  public static final MomentOfInertia robotMOI = KilogramSquareMeters.of(6.883);
  public static final double wheelCOF = 1.2;
  public static final RobotConfig ppConfig =
      new RobotConfig(
          robotMassKg.in(Kilograms),
          robotMOI.in(KilogramSquareMeters),
          new ModuleConfig(
              wheelRadiusMeters,
              maxSpeedMetersPerSec,
              wheelCOF,
              driveGearbox.withReduction(driveMotorReduction),
              driveMotorCurrentLimit,
              1),
          moduleTranslations);

  public static final PPHolonomicDriveController poseController =
      new PPHolonomicDriveController(
          new PIDConstants(7.0, 0.0, 0.0), new PIDConstants(5.0, 0.0, 0.0));

  public static final DriveTrainSimulationConfig mapleSimConfig =
      DriveTrainSimulationConfig.Default()
          .withCustomModuleTranslations(moduleTranslations)
          .withRobotMass(robotMassKg)
          // TODO: Make this depend on if we use a navx or pigeon
          .withGyro(COTS.ofPigeon2())
          .withSwerveModule(
              new SwerveModuleSimulationConfig(
                  driveGearbox,
                  turnGearbox,
                  driveMotorReduction,
                  turnMotorReduction,
                  Volts.of(0.1),
                  Volts.of(0.2),
                  wheelRadiusMeters,
                  KilogramSquareMeters.of(0.03),
                  wheelCOF));
}
