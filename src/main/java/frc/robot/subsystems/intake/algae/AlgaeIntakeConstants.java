package frc.robot.subsystems.intake.algae;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.TimeUnit;
import edu.wpi.first.units.VoltageUnit;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Mult;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;

public class AlgaeIntakeConstants {
  // The default open loop voltage settings
  public static final Voltage forwardPower = Volts.of(0.6 * 12.0);
  public static final Voltage reversePower = Volts.of(-0.6 * 12.0);

  public static final Mult<VoltageUnit, TimeUnit> coralOutThreshold =
      Volts.of(7.2).times(Seconds.of(0.5));

  // Current limits
  public static final Current maxCurrent = Amp.of(30.0);
  public static final Time maxCurrentTime = Second.of(1.0);
  public static final Current maxStatorCurrent = Amp.of(60);

  // Current to stop threshold
  public static final Current fullyInCurrent = Amp.of(5.0);
  public static final int fullyInCurrentLimitMaxCycles = 3;

  // CAN IDs
  public static final int algaeIntakeTopMotorCanId = 40;
  public static final int algaeIntakeBottomMotorCanId = 41;

  /** Repersents a motor position for the Algae Intake */
  public enum Position {
    Top(false, algaeIntakeTopMotorCanId),
    Bottom(true, algaeIntakeBottomMotorCanId);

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
