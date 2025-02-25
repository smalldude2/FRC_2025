package frc.robot.subsystems.intake.coral;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;

public class CoralIntakeConstants {
  // The default open loop voltage settings
  public static final Voltage forwardPower = Volts.of(0.6 * 12.0);
  public static final Voltage reversePower = Volts.of(-0.6 * 12.0);

  // The number of encoder counts per output shaft rotation
  // `* 4` is because quad encoders have 4 edges per pulse
  public static final double countsPerRev = 4.0 * 44.4;
  // TODO: Measure real diameter
  public static final Distance compressedWheelCircumference = Inches.of(2.0).times(Math.PI);

  // Sysid Constants
  // public static final double kP = 0.38663; // Correction proportional to error
  // public static final double kI = 0.0; // Correction proportional to the sum of
  // all error
  // public static final double kD = 0.0; // Correction proportional to change in
  // error
  // public static final double kS = 0.38945; // Feedforward proportional to
  // static friction
  // public static final double kV = 0.34011; // Feedforward proportional to
  // velocity
  // public static final double kA = 0.02668; // Feedforward proportional to
  // acceleration

  public static final double kP = 3.0; // Correction proportional to error
  public static final double kI = 0.0; // Correction proportional to the sum of all error
  public static final double kD = 0.0; // Correction proportional to change in error
  public static final double kS = 0.0; // Feedforward proportional to static friction
  public static final double kV = 0.0; // Feedforward proportional to velocity
  public static final double kA = 0.0; // Feedforward proportional to acceleration

  // Constants for coral presence sensor
  public static final int coralPresenceSensorPort = 0;
  public static final Voltage coralPresenceSensorHighThreshold = Volts.of(2.0);
  public static final Voltage coralPresenceSensorConnectedThreshold = Volts.of(0.5);

  // Coral Advance Distances
  public static final Distance forwardAdvanceDistance = Inches.of(6);
  public static final Distance reverseAdvanceDistance = forwardAdvanceDistance.unaryMinus();
  public static final Time advanceDuration = Seconds.of(0.25);

  // Current limits
  public static final Current maxCurrent = Amps.of(30.0);
  public static final Time maxCurrentTime = Seconds.of(0.5);
  public static final Current maxStatorCurrent = Amps.of(60);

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
