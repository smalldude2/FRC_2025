package frc.robot.subsystems.intake.coral;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Voltage;

public class CoralIntakeConstants {
  // The default open loop voltage settings
  public static final Voltage forwardPower = Units.Volts.of(0.6 * 12.0);
  public static final Voltage reversePower = Units.Volts.of(-0.6 * 12.0);

  // The number of encoder counts per output shaft rotation
  public static final double countsPerRev = 4.0 * 44.4;

  // Current limits
  public static final double maxCurrent = 30.0;
  public static final double maxCurrentTime = 0.5;
  public static final int maxStatorCurrent = 60;

  // CAN IDs
  public static final int coralIntakeRightMotorCanId = 50;
  public static final int coralIntakeLeftMotorCanId = 51;

  /** Repersents a motor position for the Coral Intake */
  public enum Position {
    Right(false, coralIntakeRightMotorCanId),
    Left(true, coralIntakeLeftMotorCanId);

    private final boolean inverted;
    private final int canid;

    Position(Boolean inverted, int canid) {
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
