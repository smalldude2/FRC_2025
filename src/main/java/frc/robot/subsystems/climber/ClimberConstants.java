package frc.robot.subsystems.climber;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;

/** This file exports all the constants related to the climber subsystem */
public class ClimberConstants {
  public static final Voltage extend = Units.Volts.of(0.6 * 12.0);
  public static final Voltage retract = Units.Volts.of(-0.6 * 12.0);
  // Rotation range limits
  public static final Distance topLimit = Units.Centimeters.of(90.0);
  public static final Distance bottomLimit = Units.Centimeters.of(0.0);

  // Rotation reduction constants
  public static final double gearRatio = 100;

  // Current limits
  public static final Current softCurrentLimit = Amps.of(25.0);
  public static final int softCurrentLimitMaxCycles = 5;
  public static final Current maxCurrent = Amps.of(30.0); // Battery motor controller current limit
  public static final Time maxCurrentTime =
      Seconds.of(0.5); // Time above the that will result in reducing the output
  // power
  public static final Current maxStatorCurrent =
      Amps.of(60.0); // Max motor stator current (motor runs at lower voltage
  // when not at full speed so this is always at least the
  // battery current)
  // CAN Ids
  public static final int spearMotorCanId = 2;
  public static final int armMotorCanId = 3;

  public enum Position {
    // - -> in
    // + -> out
    Spear(spearMotorCanId),
    Arm(armMotorCanId);

    private final int canid;

    Position(int canid) {
      this.canid = canid;
    }

    public int canid() {
      return this.canid;
    }
  }
}
