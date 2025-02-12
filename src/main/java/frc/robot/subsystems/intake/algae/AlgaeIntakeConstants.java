package frc.robot.subsystems.intake.algae;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Voltage;

public class AlgaeIntakeConstants {
  // TODO: Need to know the actual values
  public static final Voltage forwardPower = Units.Volts.of(0.6 * 12.0);
  public static final Voltage reversePower = Units.Volts.of(-0.6 * 12.0);

  public static final double maxCurrent = 30.0;
  public static final double maxCurrentTime = 1.0;
  public static final int maxStatorCurrent = 60;

  public static final double fullyInCurrent = 5.0;
  public static final int fullyInCurrentLimitMaxCycles = 3;

  public static final int algaeIntakeTopMotorCanId = 40;
  public static final int algaeIntakeBottomMotorCanId = 41;

  public enum Position {
    Top(false, algaeIntakeTopMotorCanId),
    Bottom(true, algaeIntakeBottomMotorCanId);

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
