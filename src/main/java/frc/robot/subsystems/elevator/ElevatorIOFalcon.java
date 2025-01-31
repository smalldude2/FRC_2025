package frc.robot.subsystems.elevator;

import static frc.robot.util.Phoenix6Util.ifOk;
import static frc.robot.util.Phoenix6Util.phoenix6StickyFault;
import static frc.robot.util.Phoenix6Util.tryUntilOk;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.HardwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.ForwardLimitTypeValue;
import com.ctre.phoenix6.signals.ForwardLimitValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.ReverseLimitTypeValue;
import com.ctre.phoenix6.signals.ReverseLimitValue;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;

public class ElevatorIOFalcon implements ElevatorIO {
  private final TalonFX elevatorMotor = new TalonFX(ElevatorConstants.elevatorMotorCanId);

  private boolean isHomed = false;

  @SuppressWarnings("resource")
  public ElevatorIOFalcon() {
    var currentLimitConfig =
        new CurrentLimitsConfigs()
            .withSupplyCurrentLimit(ElevatorConstants.maxCurrent)
            .withSupplyCurrentLowerLimit(ElevatorConstants.maxCurrent / 4.0)
            .withSupplyCurrentLimitEnable(true)
            .withSupplyCurrentLowerTime(ElevatorConstants.maxCurrentTime)
            .withStatorCurrentLimit(ElevatorConstants.maxStatorCurrent)
            .withStatorCurrentLimitEnable(true);

    var limitSwitchConfig =
        new HardwareLimitSwitchConfigs()
            .withForwardLimitType(ForwardLimitTypeValue.NormallyOpen)
            .withForwardLimitEnable(true)
            .withReverseLimitType(ReverseLimitTypeValue.NormallyOpen)
            .withReverseLimitEnable(true);

    var feedbackConfig =
        new FeedbackConfigs()
            .withSensorToMechanismRatio(ElevatorConstants.elevatorRotationsPerMeter);

    // TODO:
    var motionMagicConfig = new MotionMagicConfigs();
    motionMagicConfig.MotionMagicAcceleration = 4.0;
    motionMagicConfig.MotionMagicCruiseVelocity = 1.0;
    motionMagicConfig.MotionMagicJerk = 10.0;

    // TODO:
    var pidSlotConfig = new Slot0Configs();
    pidSlotConfig.kP = 0.0;
    pidSlotConfig.kI = 0.0;
    pidSlotConfig.kD = 0.0;
    pidSlotConfig.kS = 0.0;
    pidSlotConfig.kV = 0.0;
    pidSlotConfig.kA = 0.0;
    pidSlotConfig.kG = 0.0;

    // Add 0.25 V output to overcome static friction
    pidSlotConfig.kS = 0.25;
    // A velocity target of 1 rps results in 0.12 V output
    pidSlotConfig.kV = 0.48;
    // An acceleration of 1 rps/s requires 0.01 V output
    pidSlotConfig.kA = 0.08;

    // A position error of 2.5 rotations results in 12 V output
    pidSlotConfig.kP = 12.0;
    // no output for integrated error
    pidSlotConfig.kI = 0.0;
    // A velocity error of 1 rps results in 0.1 V
    pidSlotConfig.kD = 0.1;

    // TODO: Software limits as well

    phoenix6StickyFault = false;

    tryUntilOk(
        5,
        () ->
            elevatorMotor
                .getConfigurator()
                .apply(
                    new TalonFXConfiguration()
                        .withCurrentLimits(currentLimitConfig)
                        .withHardwareLimitSwitch(limitSwitchConfig)
                        .withFeedback(feedbackConfig)
                        .withMotionMagic(motionMagicConfig)
                        .withSlot0(pidSlotConfig)));

    tryUntilOk(5, () -> elevatorMotor.setNeutralMode(NeutralModeValue.Brake));

    if (phoenix6StickyFault) {
      // Its okay to leak this resource because this code will only run once and we
      // are already in a failure mode if this is hit
      new Alert(
              "Elevator motor (canid: "
                  + ElevatorConstants.elevatorMotorCanId
                  + ") did not initialize correctly",
              AlertType.kError)
          .set(true);
    }
  }

  public void updateInputs(ElevatorIOInputs inputs) {
    phoenix6StickyFault = false;

    ifOk(elevatorMotor::getPosition, (double value) -> inputs.positionMeters = value);
    ifOk(elevatorMotor::getVelocity, (double value) -> inputs.velocityMetersPerSec = value);
    ifOk(elevatorMotor::getMotorVoltage, (double value) -> inputs.appliedVolts = value);
    ifOk(elevatorMotor::getSupplyCurrent, (double value) -> inputs.currentSupplyAmps = value);
    ifOk(elevatorMotor::getStatorCurrent, (double value) -> inputs.currentStatorAmps = value);

    ifOk(
        elevatorMotor::getForwardLimit,
        (ForwardLimitValue value) ->
            inputs.forwardLimitSwitch = value == ForwardLimitValue.ClosedToGround);
    ifOk(
        elevatorMotor::getReverseLimit,
        (ReverseLimitValue value) ->
            inputs.reverseLimitSwitch = value == ReverseLimitValue.ClosedToGround);

    inputs.connected = !phoenix6StickyFault;
  }

  public void setHeightMeters(double meters) {
    if (isHomed) {
      // Create a Motion Magic request, voltage output
      final MotionMagicVoltage request = new MotionMagicVoltage(0);

      // Set target position
      elevatorMotor.setControl(request.withPosition(meters));
    }
  }

  public void setOpenLoop(double output) {
    elevatorMotor.setVoltage(output);
  }

  public void setHome() {
    elevatorMotor.setPosition(0);
    isHomed = true;
  }
}
