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

package frc.robot.platforms.reefscape2025.sibling.commands;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.drive.DriveConstants.normalPowerRatio;
import static frc.robot.subsystems.drive.DriveConstants.slewRateRatioAngle;
import static frc.robot.subsystems.drive.DriveConstants.slewRateRatioTranslate;
import static frc.robot.subsystems.drive.DriveConstants.slowPowerRatio;
import static frc.robot.util.Log.logf;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.platforms.reefscape2025.sibling.Robot;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;
import java.text.DecimalFormat;
import java.text.NumberFormat;
import java.util.LinkedList;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

public class DriveCommands {
  private static final double DEADBAND = 0.15;
  private static final double ANGLE_KP = 5.0;
  private static final double ANGLE_KD = 0.4;
  private static final double ANGLE_MAX_VELOCITY = 8.0;
  private static final double ANGLE_MAX_ACCELERATION = 20.0;
  private static final double FF_START_DELAY = 2.0; // Secs
  private static final double FF_RAMP_RATE = 0.1; // Volts/Sec
  private static final double WHEEL_RADIUS_MAX_VELOCITY = 0.25; // Rad/Sec
  private static final double WHEEL_RADIUS_RAMP_RATE = 0.05; // Rad/Sec^2

  private DriveCommands() {}

  /**
   * Return the velocity after applying a slew rate filter to dampen the acceleration at the
   * beginning and end of the acceration curve.
   *
   * @param drive represents the Drive we will be controlling
   * @param filter constrains the maximum delta change since the last call
   * @param x represents the x-axis component of the joystick input
   * @param y represents the y-axis component of the joystick input
   * @return Translation2d whose magnitude has been slew-ed.
   */
  private static Translation2d getSlewedVelocityTranslationFromJoysticks(
      Drive drive, SlewRateLimiter filter, double x, double y, double powerRatio) {
    double magnitudeSqr = Math.pow(MathUtil.applyDeadband(Math.hypot(x, y), DEADBAND), 2);
    double speedMeters =
        filter.calculate(
            drive.getMaxLinearSpeedMetersPerSec().in(MetersPerSecond) * magnitudeSqr / powerRatio);
    // TODO KAG log speed here -- Should be in meters per second
    if (Robot.count % 5 == 0 && Math.abs(speedMeters) > .05) {
      logf("Speed in meters per second %.2f X:%.2f y:%.2f", speedMeters, x, y);
    }
    Rotation2d direction = new Rotation2d(Math.atan2(y, x));

    // Return new linear velocity translation
    return new Pose2d(new Translation2d(), direction)
        .transformBy(new Transform2d(speedMeters, 0.0, new Rotation2d()))
        .getTranslation();
  }

  /**
   * @param drive represents the Drive we will be controlling
   * @param filter constrains the maximum delta change since the last call
   * @param omega represents the angluar component of the joystick input
   * @return provides an AngularVelocity that is constrainted by the slew rate filter
   */
  public static AngularVelocity getSlewedRotationVelocityFromJoysticks(
      Drive drive, SlewRateLimiter filter, double omega, double powerRatio) {
    // Apply rotation deadband
    omega = MathUtil.applyDeadband(omega, DEADBAND);

    // Square rotation value for more precise control
    omega = Math.copySign(Math.pow(omega, 2), omega);

    // Convert input to rad/s
    omega = omega * drive.getMaxAngularSpeedRadPerSec().in(RadiansPerSecond) / powerRatio;

    // Angular acceleration limit
    // omega = filter.calculate(omega);

    return RadiansPerSecond.of(omega);
  }

  /**
   * Field relative drive command using two joysticks (controlling linear and angular velocities).
   */
  public static Command joystickDrive(
      Drive drive,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      DoubleSupplier omegaSupplier,
      BooleanSupplier slowMode) {
    SlewRateLimiter linearRateFilter = new SlewRateLimiter(slewRateRatioTranslate);
    SlewRateLimiter rotationalRateFilter = new SlewRateLimiter(slewRateRatioAngle);
    return Commands.run(
        () -> {
          double powerRatio = slowMode.getAsBoolean() ? slowPowerRatio : normalPowerRatio;

          // Get linear velocity
          Translation2d linearVelocity =
              getSlewedVelocityTranslationFromJoysticks(
                  drive,
                  linearRateFilter,
                  xSupplier.getAsDouble(),
                  ySupplier.getAsDouble(),
                  powerRatio);

          // square omega to smooth rotation fine control
          AngularVelocity rotationalVelocity =
              getSlewedRotationVelocityFromJoysticks(
                  drive,
                  rotationalRateFilter,
                  omegaSupplier.getAsDouble(),
                  powerRatio); // Math.pow(omegaSupplier.getAsDouble(), 2));

          // Convert to field relative speeds & send command
          ChassisSpeeds speeds =
              new ChassisSpeeds(
                  linearVelocity.getX(),
                  linearVelocity.getY(),
                  rotationalVelocity.in(RadiansPerSecond));
          boolean isFlipped =
              DriverStation.getAlliance().isPresent()
                  && DriverStation.getAlliance().get() == Alliance.Red;
          drive.runVelocity(
              ChassisSpeeds.fromFieldRelativeSpeeds(
                  speeds,
                  isFlipped ? drive.getRotation().plus(Rotation2d.k180deg) : drive.getRotation()));
        },
        drive);
  }

  /**
   * Field relative drive command using joystick for linear control and PID for angular control.
   * Possible use cases include snapping to an angle, aiming at a vision target, or controlling
   * absolute rotation with a joystick.
   */
  public static Command joystickDriveAtAngle(
      Drive drive,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      Supplier<Rotation2d> rotationSupplier,
      BooleanSupplier slowMode) {

    // Create PID controller
    ProfiledPIDController angleController =
        new ProfiledPIDController(
            ANGLE_KP,
            0.0,
            ANGLE_KD,
            new TrapezoidProfile.Constraints(ANGLE_MAX_VELOCITY, ANGLE_MAX_ACCELERATION));
    angleController.enableContinuousInput(-Math.PI, Math.PI);

    SlewRateLimiter linearRateFilter = new SlewRateLimiter(slewRateRatioTranslate);

    // Construct command
    return Commands.run(
            () -> {
              double powerRatio = slowMode.getAsBoolean() ? slowPowerRatio : normalPowerRatio;

              // Get linear velocity
              Translation2d linearVelocity =
                  getSlewedVelocityTranslationFromJoysticks(
                      drive,
                      linearRateFilter,
                      xSupplier.getAsDouble(),
                      ySupplier.getAsDouble(),
                      powerRatio);

              // Calculate angular speed
              double omega =
                  angleController.calculate(
                      drive.getRotation().getRadians(), rotationSupplier.get().getRadians());

              // Convert to field relative speeds & send command
              ChassisSpeeds speeds =
                  new ChassisSpeeds(linearVelocity.getX(), linearVelocity.getY(), omega);
              boolean isFlipped =
                  DriverStation.getAlliance().isPresent()
                      && DriverStation.getAlliance().get() == Alliance.Red;
              drive.runVelocity(
                  ChassisSpeeds.fromFieldRelativeSpeeds(
                      speeds,
                      isFlipped
                          ? drive.getRotation().plus(Rotation2d.k180deg)
                          : drive.getRotation()));
            },
            drive)

        // Reset PID controller when command starts
        .beforeStarting(() -> angleController.reset(drive.getRotation().getRadians()));
  }

  public static Command resetOdometryYaw(Drive drive) {
    return Commands.runOnce(
            () -> {
              boolean isFlipped =
                  DriverStation.getAlliance().isPresent()
                      && DriverStation.getAlliance().get() == Alliance.Red;

              drive.setPose(
                  new Pose2d(
                      drive.getPose().getTranslation(),
                      isFlipped ? Rotation2d.k180deg : Rotation2d.kZero));
            },
            drive)
        .ignoringDisable(true);
  }

  /**
   * Measures the velocity feedforward constants for the drive motors.
   *
   * <p>This command should only be used in voltage control mode.
   */
  public static Command feedforwardCharacterization(Drive drive) {
    List<Double> velocitySamples = new LinkedList<>();
    List<Double> voltageSamples = new LinkedList<>();
    Timer timer = new Timer();

    return Commands.sequence(
        // Reset data
        Commands.runOnce(
            () -> {
              velocitySamples.clear();
              voltageSamples.clear();
            }),

        // Allow modules to orient
        Commands.run(
                () -> {
                  drive.runCharacterization(Volts.zero());
                },
                drive)
            .withTimeout(FF_START_DELAY),

        // Start timer
        Commands.runOnce(timer::restart),

        // Accelerate and gather data
        Commands.run(
                () -> {
                  double voltage = timer.get() * FF_RAMP_RATE;
                  drive.runCharacterization(Volts.of(voltage));
                  velocitySamples.add(drive.getFFCharacterizationVelocity());
                  voltageSamples.add(voltage);
                },
                drive)

            // When cancelled, calculate and print results
            .finallyDo(
                () -> {
                  int n = velocitySamples.size();
                  double sumX = 0.0;
                  double sumY = 0.0;
                  double sumXY = 0.0;
                  double sumX2 = 0.0;
                  for (int i = 0; i < n; i++) {
                    sumX += velocitySamples.get(i);
                    sumY += voltageSamples.get(i);
                    sumXY += velocitySamples.get(i) * voltageSamples.get(i);
                    sumX2 += velocitySamples.get(i) * velocitySamples.get(i);
                  }
                  double kS = (sumY * sumX2 - sumX * sumXY) / (n * sumX2 - sumX * sumX);
                  double kV = (n * sumXY - sumX * sumY) / (n * sumX2 - sumX * sumX);

                  NumberFormat formatter = new DecimalFormat("#0.00000");
                  System.out.println("********** Drive FF Characterization Results **********");
                  System.out.println("\tkS: " + formatter.format(kS));
                  System.out.println("\tkV: " + formatter.format(kV));
                }));
  }

  /** Measures the robot's wheel radius by spinning in a circle. */
  public static Command wheelRadiusCharacterization(Drive drive) {
    SlewRateLimiter limiter = new SlewRateLimiter(WHEEL_RADIUS_RAMP_RATE);
    WheelRadiusCharacterizationState state = new WheelRadiusCharacterizationState();

    return Commands.parallel(
        // Drive control sequence
        Commands.sequence(
            // Reset acceleration limiter
            Commands.runOnce(
                () -> {
                  limiter.reset(0.0);
                }),

            // Turn in place, accelerating up to full speed
            Commands.run(
                () -> {
                  double speed = limiter.calculate(WHEEL_RADIUS_MAX_VELOCITY);
                  drive.runVelocity(new ChassisSpeeds(0.0, 0.0, speed));
                },
                drive)),

        // Measurement sequence
        Commands.sequence(
            // Wait for modules to fully orient before starting measurement
            Commands.waitSeconds(1.0),

            // Record starting measurement
            Commands.runOnce(
                () -> {
                  state.positions = drive.getWheelRadiusCharacterizationPositions();
                  state.lastAngle = drive.getRotation();
                  state.gyroDelta = 0.0;
                }),

            // Update gyro delta
            Commands.run(
                    () -> {
                      var rotation = drive.getRotation();
                      state.gyroDelta += Math.abs(rotation.minus(state.lastAngle).getRadians());
                      state.lastAngle = rotation;
                    })

                // When cancelled, calculate and print results
                .finallyDo(
                    () -> {
                      double[] positions = drive.getWheelRadiusCharacterizationPositions();
                      double wheelDelta = 0.0;
                      for (int i = 0; i < 4; i++) {
                        wheelDelta += Math.abs(positions[i] - state.positions[i]) / 4.0;
                      }
                      double wheelRadius =
                          DriveConstants.driveBaseRadius
                              .times(state.gyroDelta)
                              .div(wheelDelta)
                              .in(Meters);

                      NumberFormat formatter = new DecimalFormat("#0.000");
                      System.out.println(
                          "********** Wheel Radius Characterization Results **********");
                      System.out.println(
                          "\tWheel Delta: " + formatter.format(wheelDelta) + " radians");
                      System.out.println(
                          "\tGyro Delta: " + formatter.format(state.gyroDelta) + " radians");
                      System.out.println(
                          "\tWheel Radius: "
                              + formatter.format(wheelRadius)
                              + " meters, "
                              + formatter.format(
                                  edu.wpi.first.math.util.Units.metersToInches(wheelRadius))
                              + " inches");
                    })));
  }

  private static class WheelRadiusCharacterizationState {
    double[] positions = new double[4];
    Rotation2d lastAngle = new Rotation2d();
    double gyroDelta = 0.0;
  }
}
