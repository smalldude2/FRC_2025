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

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.drive.DriveConstants.*;
import static frc.robot.util.Log.logf;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.platforms.reefscape2025.sibling.Robot;
import frc.robot.util.ConnectionAlertHelper;
import org.littletonrobotics.junction.Logger;

/** This class implements the logic for managing each swerve module */
public class Module {
  private final ModuleIO io;
  private final ModuleIOInputsAutoLogged inputs = new ModuleIOInputsAutoLogged();
  private final int index;

  private SwerveModulePosition[] odometryPositions = new SwerveModulePosition[] {};

  public Module(ModuleIO io, int index) {
    this.io = io;
    this.index = index;
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Drive/Module" + Integer.toString(index), inputs);

    // Calculate positions for odometry
    int sampleCount = inputs.odometryTimestamps.length; // All signals are sampled together
    odometryPositions = new SwerveModulePosition[sampleCount];
    for (int i = 0; i < sampleCount; i++) {
      Distance positionMeters = wheelRadiusMeters.times(inputs.odometryDrivePositionsRad[i]);
      Rotation2d angle = inputs.odometryTurnPositions[i];
      odometryPositions[i] = new SwerveModulePosition(positionMeters, angle);
    }

    // Update alerts
    ConnectionAlertHelper.reportConnected(
        "Swerve Drive Motor, Module: " + Integer.toString(index), inputs.driveConnected);
    ConnectionAlertHelper.reportConnected(
        "Swerve Turn Motor, Module: " + Integer.toString(index), inputs.turnConnected);
  }

  public void runSetpoint(SwerveModuleState state, int i) {
    // Optimize velocity setpoint
    state.optimize(getAngle());
    state.cosineScale(inputs.turnPosition); // TODO What does this do?
    double gearRatio = DriveConstants.moduleTypes[i].driveReduction;
    double wheelCircumference = wheelRadiusMeters.in(Meters) * 2 * Math.PI;
    double radPerRev = 2 * Math.PI;
    double sp = state.speedMetersPerSecond * (1 / wheelCircumference) * gearRatio * radPerRev;
    double motorSp = getVelocityMetersPerSec();
    double motorAngle = getAngle().getRotations();
    if ((Robot.count % 5 == 0) && (Math.abs(sp) > .05)) {
      logf(
          "ID:%d CalRPS:%.4f MotMPS:%.4f ReqMPS:%.4f ReqFPS:%.4f RotAng:%.4f RotMotAng:%.4f Gear:%f",
          i,
          sp,
          motorSp,
          state.speedMetersPerSecond,
          state.speedMetersPerSecond * 3.281,
          state.angle.getRotations(),
          motorAngle,
          gearRatio);
    }
    io.setDriveVelocity(sp);
    io.setTurnPosition(state.angle);
  }

  /** Runs the module with the specified setpoint state. Mutates the state to optimize it. */
  // public void runSetpointTestVersion(SwerveModuleState state, int i) {
  //   // Optimize velocity setpoint
  //   state.optimize(getAngle());
  //   state.cosineScale(inputs.turnPosition);

  //   // Apply setpoints
  //   // todo Check/fix this type.
  //   double sp = state.speedMetersPerSecond / wheelRadiusMeters.in(Meters);
  //   sp *= 10.5;
  //   if ((Robot.count % 20 == 9) && (Math.abs(sp) > .05)) {
  //     // TODO KAG LOG -- motor parameters to each drive wheel
  //     double gearRatio = DriveConstants.moduleTypes[i].driveReduction;
  //     logf(
  //         "M:%d Calc RADps:%.2f meterps:%.2f angle:%.2f gear ratio:%f",
  //         i, sp, state.speedMetersPerSecond, state.angle, gearRatio);
  //   }
  //   io.setDriveVelocity(sp);
  //   io.setTurnPosition(state.angle);
  // }

  /** Runs the module with the specified output while controlling to zero degrees. */
  public void runCharacterization(Voltage output) {
    io.setDriveOpenLoop(output);
    io.setTurnPosition(new Rotation2d());
  }

  /** Disables all outputs to motors. */
  public void stop() {
    io.setDriveOpenLoop(Volts.zero());
    io.setTurnOpenLoop(Volts.zero());
  }

  /** Returns the current turn angle of the module. */
  public Rotation2d getAngle() {
    return inputs.turnPosition;
  }

  /** Returns the current drive position of the module in meters. */
  public Distance getPositionMeters() {
    // todo Check/fix this type.
    return Meters.of(wheelRadiusMeters.in(Meters) * (inputs.drivePositionRad).in(Radians));
  }

  /** Returns the current drive velocity of the module in meters per second. */
  public double getVelocityMetersPerSec() {
    return inputs.driveVelocityRadPerSec.in(RadiansPerSecond) * wheelRadiusMeters.in(Meters);
  }

  /** Returns the module position (turn angle and drive position). */
  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(getPositionMeters(), getAngle());
  }

  /** Returns the module state (turn angle and drive velocity). */
  public SwerveModuleState getState() {
    return new SwerveModuleState(getVelocityMetersPerSec(), getAngle());
  }

  /** Returns the module positions received this cycle. */
  public SwerveModulePosition[] getOdometryPositions() {
    return odometryPositions;
  }

  /** Returns the timestamps of the samples received this cycle. */
  public double[] getOdometryTimestamps() {
    return inputs.odometryTimestamps;
  }

  /** Returns the module position in radians. */
  public double getWheelRadiusCharacterizationPosition() {
    return inputs.drivePositionRad.in(Radians);
  }

  /** Returns the module velocity in rad/sec. */
  public double getFFCharacterizationVelocity() {
    return inputs.driveVelocityRadPerSec.in(RadiansPerSecond);
  }
}
