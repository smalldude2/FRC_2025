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
  public static final LinearVelocity maxSpeedMetersPerSec =
      TalonFXConstants.kSpeedAt12Volts; // Mk4n
  public static final LinearVelocity ppMaxSpeedMetersPerSec = MetersPerSecond.of(3.3); // Mk4n
  // public static final double maxSpeedMetersPerSec = 4.8; // Mk4i
  public static final double angularSpeedLimitMultiplier = 0.3;
  public static final Frequency odometryFrequency = Hertz.of(100.0); // Hz
  // public static final Distance trackWidth = Inches.of(24.75);
  // public static final Distance wheelBase = Inches.of(24.75);
  public static final Distance bumperSize = Inches.of(36);
  public static final Distance driveBaseRadius =
      Meters.of(
          Math.max(
              Math.max(
                  Math.hypot(
                      TalonFXConstants.FrontLeft.LocationX, TalonFXConstants.FrontLeft.LocationY),
                  Math.hypot(
                      TalonFXConstants.FrontRight.LocationX,
                      TalonFXConstants.FrontRight.LocationY)),
              Math.max(
                  Math.hypot(
                      TalonFXConstants.BackLeft.LocationX, TalonFXConstants.BackLeft.LocationY),
                  Math.hypot(
                      TalonFXConstants.BackRight.LocationX,
                      TalonFXConstants.BackRight.LocationY))));
  public static final Translation2d[] moduleTranslations =
      new Translation2d[] {
        new Translation2d(
            TalonFXConstants.FrontLeft.LocationX, TalonFXConstants.FrontLeft.LocationY),
        new Translation2d(
            TalonFXConstants.FrontRight.LocationX, TalonFXConstants.FrontRight.LocationY),
        new Translation2d(TalonFXConstants.BackLeft.LocationX, TalonFXConstants.BackLeft.LocationY),
        new Translation2d(
            TalonFXConstants.BackRight.LocationX, TalonFXConstants.BackRight.LocationY)
      };

  // TODO KAG Differemt Module types MK4I / MK4N
  public static final SwerveModuleType frontLeftType = SwerveModuleType.Mk4iL2;
  public static final SwerveModuleType frontRightType = SwerveModuleType.Mk4iL2;
  public static final SwerveModuleType backLeftType = SwerveModuleType.Mk4nL2;
  public static final SwerveModuleType backRightType = SwerveModuleType.Mk4nL2;

  public static final SwerveModuleType[] moduleTypes =
      new SwerveModuleType[] {frontLeftType, frontRightType, backLeftType, backRightType};

  public static final double slewRateRatioTranslate = 17;
  public static final double slewRateRatioAngle = 4 * Math.PI;

  // Reduction, Bigger = Slower
  // The max speed gets divided by this number
  public static final double normalPowerRatio = 1.0;
  public static final double slowPowerRatio = 5.0;

  public static final boolean useSwerveSetpointGenerator = false;
  public static final AngularVelocity maxSwerveRotationRate = RotationsPerSecond.of(5.0);

  // Zeroed rotation values for each module, see setup instructions
  public static final Rotation2d frontLeftZeroRotation = new Rotation2d(0.0);
  public static final Rotation2d frontRightZeroRotation = new Rotation2d(0.0);
  public static final Rotation2d backLeftZeroRotation = new Rotation2d(0.0);
  public static final Rotation2d backRightZeroRotation = new Rotation2d(0.0);

  // Device CAN IDs
  public static final int pigeonCanId = TalonFXConstants.DrivetrainConstants.Pigeon2Id;

  public static final int frontLeftDriveCanId = TalonFXConstants.FrontLeft.DriveMotorId;
  public static final int backLeftDriveCanId = TalonFXConstants.BackLeft.DriveMotorId;
  public static final int frontRightDriveCanId = TalonFXConstants.FrontRight.DriveMotorId;
  public static final int backRightDriveCanId = TalonFXConstants.BackRight.DriveMotorId;

  public static final int frontLeftTurnCanId = TalonFXConstants.FrontLeft.SteerMotorId;
  public static final int backLeftTurnCanId = TalonFXConstants.BackLeft.SteerMotorId;
  public static final int frontRightTurnCanId = TalonFXConstants.FrontRight.SteerMotorId;
  public static final int backRightTurnCanId = TalonFXConstants.BackRight.SteerMotorId;

  public static final int frontLeftEncoderCanId = TalonFXConstants.FrontLeft.EncoderId;
  public static final int backLeftEncoderCanId = TalonFXConstants.BackLeft.EncoderId;
  public static final int frontRightEncoderCanId = TalonFXConstants.FrontRight.EncoderId;
  public static final int backRightEncoderCanId = TalonFXConstants.BackRight.EncoderId;

  public static final boolean navxInverted = false;

  // Drive motor configuration
  public static final Current driveMotorCurrentLimit = TalonFXConstants.kSlipCurrent;
  public static final Distance wheelRadiusMeters = TalonFXConstants.kWheelRadius;
  //   public static final double driveMotorReduction = TalonFXConstants.kDriveGearRatio;
  public static final DCMotor driveGearbox = DCMotor.getKrakenX60(1);

  public static final double odometryNoiseTranslate = 0.005;
  public static final double odometryNoiseAngle = 0.02;
  public static final double visionNoise = 0.05;

  // Turn motor configuration
  public static final boolean turnInverted = true;
  public static final Current turnMotorCurrentLimit = Amp.of(20);
  // public static final double turnMotorReduction = 150.0 / 7.0; // Mk4i
  //   public static final double turnMotorReduction = 18.75; // Mk4n
  public static final DCMotor turnGearbox = DCMotor.getKrakenX60(1);

  // Turn encoder configuration
  public static final boolean turnEncoderInverted = false;

  // PathPlanner configuration

  // todo: Change the mass
  public static final Mass robotMassKg = Pounds.of(135);
  // todo: Change the moment of inertia
  public static final MomentOfInertia robotMOI = KilogramSquareMeters.of(9.0);
  public static final double wheelCOF = 1.2;
  public static final RobotConfig ppConfig =
      new RobotConfig(
          robotMassKg.in(Kilograms),
          robotMOI.in(KilogramSquareMeters),
          new ModuleConfig(
              wheelRadiusMeters,
              ppMaxSpeedMetersPerSec,
              wheelCOF,
              driveGearbox.withReduction(SwerveModuleType.DEFAULT.driveReduction),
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
          // todo: Make this depend on if we use a navx or pigeon
          .withGyro(COTS.ofPigeon2())
          .withSwerveModule(
              new SwerveModuleSimulationConfig(
                  driveGearbox,
                  turnGearbox,
                  SwerveModuleType.DEFAULT.driveReduction,
                  SwerveModuleType.DEFAULT.turnReduction,
                  TalonFXConstants.kDriveFrictionVoltage,
                  TalonFXConstants.kSteerFrictionVoltage,
                  wheelRadiusMeters,
                  KilogramSquareMeters.of(0.03),
                  wheelCOF));
}
