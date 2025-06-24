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

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.util.OpenLoopIO;
import org.littletonrobotics.junction.AutoLog;

/** This interface repersents an arbitrary swerve module hardware implementation */
public interface ModuleIO extends OpenLoopIO {
  @AutoLog
  public static class ModuleIOInputs {
    public boolean driveConnected = false;
    public Angle drivePositionRad = Radian.zero();
    public AngularVelocity driveVelocityRadPerSec = RadiansPerSecond.zero();
    public Voltage driveBusVolts = Volt.zero();
    public Voltage driveAppliedVolts = Volt.zero();
    public Current driveCurrentAmps = Amp.zero();

    public boolean turnConnected = false;
    public boolean turnEncoderConnected = false;
    public Rotation2d turnAbsolutePosition = new Rotation2d();
    public Rotation2d turnPosition = new Rotation2d();
    public AngularVelocity turnVelocityRadPerSec = RadiansPerSecond.zero();
    public Voltage turnBusVolts = Volt.zero();
    public Voltage turnAppliedVolts = Volt.zero();
    public Current turnCurrentAmps = Amp.zero();

    public double[] odometryTimestamps = new double[] {};
    public double[] odometryDrivePositionsRad = new double[] {};
    public Rotation2d[] odometryTurnPositions = new Rotation2d[] {};
  }

  /** Updates the set of loggable inputs. */
  public void updateInputs(ModuleIOInputs inputs);

  /** Run the drive motor at the specified open loop value. */
  public void setDriveOpenLoop(Voltage output);

  /** Run the turn motor at the specified open loop value. */
  public void setTurnOpenLoop(Voltage output);

  /** Run the drive motor at the specified velocity. */
  // todo: Use units api
  public void setDriveVelocity(double velocityRadPerSec);

  /** Run the turn motor to the specified rotation. */
  public void setTurnPosition(Rotation2d rotation);

  @Override
  default void setOpenLoop(Voltage output) {
    setTurnPosition(Rotation2d.kZero);
    setDriveOpenLoop(output);
  }

  public class ModuleIONoop implements ModuleIO {
    @Override
    public void updateInputs(ModuleIOInputs inputs) {}

    @Override
    public void setDriveOpenLoop(Voltage output) {}

    @Override
    public void setTurnOpenLoop(Voltage output) {}

    @Override
    public void setDriveVelocity(double velocityRadPerSec) {}

    @Override
    public void setTurnPosition(Rotation2d rotation) {}
  }
}
