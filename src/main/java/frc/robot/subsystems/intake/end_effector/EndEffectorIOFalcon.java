package frc.robot.subsystems.intake.end_effector;

import static frc.robot.util.Phoenix6Util.ifOk;
import static frc.robot.util.Phoenix6Util.phoenix6StickyFault;
import static frc.robot.util.Phoenix6Util.tryUntilOk;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;

public class EndEffectorIOFalcon implements EndEffectorIO {
  private final TalonFX endEffectorMotor = new TalonFX(EndEffectorConstants.endEffectorMotorCanId);
  private final CANcoder canCoder = new CANcoder(EndEffectorConstants.endEffectorCanCoderCanId);

  @SuppressWarnings("resource")
  public EndEffectorIOFalcon() {
    var motorOutputConfig =
        new MotorOutputConfigs().withInverted(InvertedValue.CounterClockwise_Positive);

    var currentLimitConfig =
        new CurrentLimitsConfigs()
            .withSupplyCurrentLimit(EndEffectorConstants.maxCurrent)
            .withSupplyCurrentLowerLimit(EndEffectorConstants.maxCurrent / 4.0)
            .withSupplyCurrentLimitEnable(true)
            .withSupplyCurrentLowerTime(EndEffectorConstants.maxCurrentTime)
            .withStatorCurrentLimit(EndEffectorConstants.maxStatorCurrent)
            .withStatorCurrentLimitEnable(true);

    var feedbackConfig =
        new FeedbackConfigs()
            .withSensorToMechanismRatio(1.0)
            .withRotorToSensorRatio(EndEffectorConstants.gearRatio)
            .withRemoteCANcoder(canCoder);

    var motionMagicConfig = new MotionMagicConfigs();
    motionMagicConfig.MotionMagicAcceleration = 0.0;
    motionMagicConfig.MotionMagicCruiseVelocity = 0.0;
    motionMagicConfig.MotionMagicJerk = 0.0;

    var pidSlotConfig = new Slot0Configs().withGravityType(GravityTypeValue.Arm_Cosine);
    pidSlotConfig.kP = 0.0;
    pidSlotConfig.kI = 0.0;
    pidSlotConfig.kD = 0.0;
    pidSlotConfig.kS = 0.0;
    pidSlotConfig.kV = 0.0;
    pidSlotConfig.kA = 0.0;
    pidSlotConfig.kG = 0.0;

    phoenix6StickyFault = false;

    tryUntilOk(
        5,
        () ->
            endEffectorMotor
                .getConfigurator()
                .apply(
                    new TalonFXConfiguration()
                        .withMotorOutput(motorOutputConfig)
                        .withCurrentLimits(currentLimitConfig)
                        .withFeedback(feedbackConfig)
                        .withMotionMagic(motionMagicConfig)
                        .withSlot0(pidSlotConfig)));

    tryUntilOk(5, () -> endEffectorMotor.setNeutralMode(NeutralModeValue.Brake));

    if (phoenix6StickyFault) {
      // Its okay to leak this resource because this code will only run once and we
      // are already in a failure mode if this is hit
      new Alert(
              "End Effector motor (canid: "
                  + EndEffectorConstants.endEffectorMotorCanId
                  + ") did not initialize correctly",
              AlertType.kError)
          .set(true);
    }
  }

  public void updateInputs(EndEffectorIOInputs inputs) {
    phoenix6StickyFault = false;

    ifOk(endEffectorMotor::getPosition, (Angle value) -> inputs.position = value);
    ifOk(endEffectorMotor::getVelocity, (AngularVelocity value) -> inputs.velocity = value);
    ifOk(endEffectorMotor::getMotorVoltage, (double value) -> inputs.appliedVolts = value);
    ifOk(endEffectorMotor::getSupplyCurrent, (double value) -> inputs.currentSupplyAmps = value);
    ifOk(endEffectorMotor::getStatorCurrent, (double value) -> inputs.currentStatorAmps = value);

    inputs.connected = !phoenix6StickyFault;
  }

  public void setAngle(Angle angle) {
    // Create a Motion Magic request, voltage output
    final MotionMagicVoltage request = new MotionMagicVoltage(0);

    // Set target position
    endEffectorMotor.setControl(request.withPosition(angle.in(Units.Rotations)));
  }

  public void setOpenLoop(Voltage output) {
    endEffectorMotor.setVoltage(output.in(Units.Volts));
  }

  public void enableOpenLoopSoftwareLimitSwitches() {
    endEffectorMotor
        .getConfigurator()
        .apply(
            new SoftwareLimitSwitchConfigs()
                .withForwardSoftLimitEnable(true)
                .withForwardSoftLimitThreshold(
                    EndEffectorConstants.topLimit.in(Units.Rotations) - 0.05)
                .withReverseSoftLimitEnable(true)
                .withReverseSoftLimitThreshold(
                    EndEffectorConstants.bottomLimit.in(Units.Rotations) + 0.05));
  }

  public void disableOpenLoopSoftwareLimitSwitches() {
    endEffectorMotor
        .getConfigurator()
        .apply(
            new SoftwareLimitSwitchConfigs()
                .withForwardSoftLimitEnable(false)
                .withReverseSoftLimitEnable(false));
  }
}
