package frc.robot.subsystems.intake.coral;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;

public class CoralIntakeConstants {
  // The default open loop voltage settings
  public static final Voltage forwardPower = Volts.of(0.6 * 12.0);
  public static final Voltage reversePower = Volts.of(-0.6 * 12.0);

  // The number of encoder counts per output shaft rotation
  public static final double countsPerRev = 4.0 * 44.4;
  // TODO: Measure real diameter
  public static final Distance compressedWheelCircumference = Inches.of(2.0).times(Math.PI);

  // Constants for coral presence sensor
  public static final int coralPresenceSensorPort = 0;
  public static final Voltage coralPresenceSensorHighThreshold = Volts.of(2.0);
  public static final Voltage coralPresenceSensorConnectedThreshold = Volts.of(0.5);

  // Coral Advance Distances
  public static final Distance forwardAdvanceDistance = Inches.of(6);
  public static final Distance reverseAdvanceDistance = forwardAdvanceDistance.unaryMinus();

  // Current limits
  public static final double maxCurrent = 30.0;
  public static final double maxCurrentTime = 0.5;
  public static final int maxStatorCurrent = 60;

  // CAN IDs
  public static final int coralIntakeRightMotorCanId = 50;
  public static final int coralIntakeLeftMotorCanId = 51;

  public static final double positionTolerance = 0.1 * countsPerRev;

  /** Repersents a motor position for the Coral Intake */
  public enum Position {
    Right(false, coralIntakeRightMotorCanId),
    Left(true, coralIntakeLeftMotorCanId);

    private final boolean inverted;
    private final int canid;

    Position(boolean inverted, int canid) {
      this.inverted = inverted;
      this.canid = canid;
    }

    public boolean inverted() {
      return this.inverted;
    }

    public int canid() {
      return this.canid;
    }
  }
}
