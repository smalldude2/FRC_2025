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

import static edu.wpi.first.units.Units.Hertz;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static frc.robot.subsystems.drive.DriveConstants.*;

import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import java.util.Queue;

/** IO implementation for NavX. */
public class GyroIONavX implements GyroIO {
  private final AHRS navX = new AHRS(NavXComType.kMXP_SPI, (byte) odometryFrequency.in(Hertz));

  private Queue<Double> yawPositionQueue;
  private Queue<Double> yawTimestampQueue;

  public GyroIONavX() {
    // yawTimestampQueue = SparkOdometryThread.getInstance().makeTimestampQueue();
    // yawPositionQueue = SparkOdometryThread.getInstance().registerSignal(navX::getAngle);
  }

  @Override
  public void updateInputs(GyroIOInputs inputs) {
    // Lazy init yawPositionQueue and yawTimestampQueue depending on which odometry threads are
    // running
    if (yawTimestampQueue == null || yawPositionQueue == null) {
      if (SparkOdometryThread.STARTED && !PhoenixOdometryThread.STARTED) {
        yawTimestampQueue = SparkOdometryThread.getInstance().makeTimestampQueue();
        yawPositionQueue = SparkOdometryThread.getInstance().registerSignal(navX::getAngle);
      } else if (PhoenixOdometryThread.STARTED && !SparkOdometryThread.STARTED) {
        yawTimestampQueue = PhoenixOdometryThread.getInstance().makeTimestampQueue();
        yawPositionQueue = PhoenixOdometryThread.getInstance().registerSignal(navX::getAngle);
      } else {
        throw new RuntimeException(
            "Unable to determine which odometry thread backend to use for navx");
      }
    }

    inputs.connected = navX.isConnected();
    inputs.yawPosition = Rotation2d.fromDegrees(-navX.getAngle() * (navxInverted ? -1.0 : 1.0));
    inputs.yawVelocityRadPerSec =
        RadiansPerSecond.of(
            Units.degreesToRadians(-navX.getRawGyroZ() * (navxInverted ? -1.0 : 1.0)));

    inputs.odometryYawTimestamps =
        yawTimestampQueue.stream().mapToDouble((Double value) -> value).toArray();
    inputs.odometryYawPositions =
        yawPositionQueue.stream()
            .map((Double value) -> Rotation2d.fromDegrees(-value * (navxInverted ? -1.0 : 1.0)))
            .toArray(Rotation2d[]::new);
    yawTimestampQueue.clear();
    yawPositionQueue.clear();
  }
}
