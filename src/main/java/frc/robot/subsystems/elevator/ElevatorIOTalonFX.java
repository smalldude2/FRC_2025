package frc.robot.subsystems.elevator;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;
import static edu.wpi.first.units.Units.Second;
import static frc.robot.util.Phoenix6Util.ifOk;
import static frc.robot.util.Phoenix6Util.phoenix6StickyFault;
import static frc.robot.util.Phoenix6Util.tryUntilOk;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.HardwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.ForwardLimitTypeValue;
import com.ctre.phoenix6.signals.ForwardLimitValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.ReverseLimitTypeValue;
import com.ctre.phoenix6.signals.ReverseLimitValue;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;

public class ElevatorIOTalonFX implements ElevatorIO {
  private final TalonFX elevatorMotor = new TalonFX(ElevatorConstants.elevatorMotorCanId);

  private long positionSetpointCounter = 0;
  private boolean isHomed = false;

  @SuppressWarnings("resource")
  public ElevatorIOTalonFX() {
    var motorOutputConfig =
        new MotorOutputConfigs().withInverted(InvertedValue.CounterClockwise_Positive);

    var currentLimitConfig =
        new CurrentLimitsConfigs()
            .withSupplyCurrentLimit(ElevatorConstants.maxCurrent)
            .withSupplyCurrentLowerLimit(ElevatorConstants.maxCurrent.div(4.0))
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
        new FeedbackConfigs().withSensorToMechanismRatio(ElevatorConstants.motorRotationsPerMeter);

    var motionMagicConfig = new MotionMagicConfigs();
    motionMagicConfig.MotionMagicJerk =
        ElevatorConstants.jerkLimit.in(MetersPerSecondPerSecond.per(Second));
    motionMagicConfig.MotionMagicAcceleration =
        ElevatorConstants.accelerationLimit.in(MetersPerSecondPerSecond);
    motionMagicConfig.MotionMagicCruiseVelocity =
        ElevatorConstants.velocityLimit.in(MetersPerSecond);

    var pidSlotConfig = new Slot0Configs();
    pidSlotConfig.kP = ElevatorConstants.kP;
    pidSlotConfig.kI = ElevatorConstants.kI;
    pidSlotConfig.kD = ElevatorConstants.kD;
    pidSlotConfig.kS = ElevatorConstants.kS;
    pidSlotConfig.kV = ElevatorConstants.kV;
    pidSlotConfig.kA = ElevatorConstants.kA;
    pidSlotConfig.kG = ElevatorConstants.kG;

    phoenix6StickyFault = false;

    tryUntilOk(
        5,
        () ->
            elevatorMotor
                .getConfigurator()
                .apply(
                    new TalonFXConfiguration()
                        .withMotorOutput(motorOutputConfig)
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

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    phoenix6StickyFault = false;

    // We use the `double` override since we specified a sensor to mechanism ration
    // that includes the unit conversion from rotations to meters
    ifOk(elevatorMotor::getPosition, (double value) -> inputs.position = Meters.of(value));
    ifOk(elevatorMotor::getVelocity, (double value) -> inputs.velocity = MetersPerSecond.of(value));

    ifOk(elevatorMotor::getMotorVoltage, (Voltage value) -> inputs.appliedVolts = value);
    ifOk(elevatorMotor::getSupplyCurrent, (Current value) -> inputs.currentSupplyAmps = value);
    ifOk(elevatorMotor::getStatorCurrent, (Current value) -> inputs.currentStatorAmps = value);

    ifOk(
        elevatorMotor::getForwardLimit,
        (ForwardLimitValue value) ->
            inputs.forwardLimitSwitch = value == ForwardLimitValue.ClosedToGround);
    ifOk(
        elevatorMotor::getReverseLimit,
        (ReverseLimitValue value) ->
            inputs.reverseLimitSwitch = value == ReverseLimitValue.ClosedToGround);

    inputs.positionSetpointCounter = positionSetpointCounter;

    inputs.connected = !phoenix6StickyFault;
  }

  @Override
  public void setHeight(Distance dist) {
    if (isHomed) {
      // Create a Motion Magic request, voltage output
      MotionMagicVoltage request = new MotionMagicVoltage(dist.in(Meters));

      // Set target position
      elevatorMotor.setControl(request);

      positionSetpointCounter++;
    }
  }

  @Override
  public void setOpenLoop(Voltage output) {
    elevatorMotor.setVoltage(output.in(Units.Volts));
  }

  @Override
  public void setHome() {
    elevatorMotor.setPosition(0);
    isHomed = true;
  }

  public void enableOpenLoopSoftwareLimitSwitches() {
    elevatorMotor
        .getConfigurator()
        .apply(
            new SoftwareLimitSwitchConfigs()
                .withForwardSoftLimitEnable(true)
                .withForwardSoftLimitThreshold(ElevatorConstants.topLimit.in(Meters) - 0.05)
                .withReverseSoftLimitEnable(true)
                .withReverseSoftLimitThreshold(0.05));
  }

  public void disableOpenLoopSoftwareLimitSwitches() {
    elevatorMotor
        .getConfigurator()
        .apply(
            new SoftwareLimitSwitchConfigs()
                .withForwardSoftLimitEnable(false)
                .withReverseSoftLimitEnable(false));
  }
}
