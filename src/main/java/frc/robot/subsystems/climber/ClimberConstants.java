package frc.robot.subsystems.climber;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;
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
    public static final double maxCurrentSoft = 25.0; // When to log high current
    public static final int currentLimitSoftMaxCycles = 3; // Cycles above the soft current limit before logging
    public static final double maxCurrent = 30.0; // Battery motor controller current limit
    public static final double maxCurrentTime = 0.5; // Time above the battery current limit until reducing limit
    public static final double maxStatorCurrent = 60.0; // Max motor stator current (motor runs at lower voltage when
    // not
    // at full speed so this is always at least the battery current)

    // CAN Ids
    public static final int spearMotorCanId = 20;
    public static final int armMotorCanId = 21;

    public enum Position {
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
