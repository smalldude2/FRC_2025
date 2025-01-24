package frc.robot.subsystems.elevator;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.HardwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.filter.Debouncer;

public class ElevatorIOFalcon implements ElevatorIO {
    private final TalonFX elevatorMotor = new TalonFX(ElevatorConstants.elevatorMotorCanId);

    private final Debouncer elevatorConnectedDebounce = new Debouncer(0.5);

    public ElevatorIOFalcon() {
        var currentLimitConfig = new CurrentLimitsConfigs()
                .withSupplyCurrentLimit(ElevatorConstants.maxCurrent)
                .withSupplyCurrentLowerLimit(ElevatorConstants.maxCurrent / 4.0)
                .withSupplyCurrentLimitEnable(true)
                .withSupplyCurrentLowerTime(ElevatorConstants.maxCurrentTime)
                .withStatorCurrentLimit(ElevatorConstants.maxStatorCurrent)
                .withStatorCurrentLimitEnable(true);

        var limitSwitchConfig = new HardwareLimitSwitchConfigs()
                .withForwardLimitType(ElevatorConstants.forwardLimitType)
                .withForwardLimitEnable(true)
                .withReverseLimitType(ElevatorConstants.reverseLimitType)
                .withReverseLimitEnable(true);

        elevatorMotor.getConfigurator().apply(
                new TalonFXConfiguration()
                        .withCurrentLimits(currentLimitConfig)
                        .withHardwareLimitSwitch(limitSwitchConfig));

        // TODO: Set gear ratio and conversion factor

        elevatorMotor.setNeutralMode(NeutralModeValue.Brake);
    }

    public void updateInputs(ElevatorIOInputs inputs) {
        throw new Exception();
    }

    public void setHeightMeters(double meters) {
    }

    public void setOpenLoop(double output) {
        elevatorMotor.set(output);
    }

    public void setHome() {
    }
}
