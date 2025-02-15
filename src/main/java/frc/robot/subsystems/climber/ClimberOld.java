package frc.robot.subsystems.climber;

import static frc.robot.util.Phoenix6Util.tryUntilOk;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.HardwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.ForwardLimitTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.ReverseLimitTypeValue;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.util.Phoenix6Util;

public class ClimberOld extends SubsystemBase {
  // TODO: review all these constants
  public static final int horizontalMotorCanId = 1;
  public static final int diagonalMotorCanId = 2;
  public static final double maxCurrent = 30;
  public static final double maxCurrentTime = 5;
  public static final double maxStatorCurrent = 60;
  // TODO: calculate the proper ratios
  public static final double horizontalMotorRotationsPerMeter = 242;
  public static final double diagonalMotorRotationsPerMeter = 242;
  private final TalonFX horizontalMotor = new TalonFX(horizontalMotorCanId);
  private final TalonFX diagonalMotor = new TalonFX(diagonalMotorCanId);
  private boolean isHomed = false;

  public ClimberOld() {
    var motorOutputConfig =
        new MotorOutputConfigs().withInverted(InvertedValue.CounterClockwise_Positive);

    var currentLimitConfig =
        new CurrentLimitsConfigs()
            .withSupplyCurrentLimit(maxCurrent)
            .withSupplyCurrentLowerLimit(maxCurrent / 4.0)
            .withSupplyCurrentLimitEnable(true)
            .withSupplyCurrentLowerTime(maxCurrentTime)
            .withStatorCurrentLimit(maxStatorCurrent)
            .withStatorCurrentLimitEnable(true);

    var limitSwitchConfig =
        new HardwareLimitSwitchConfigs()
            .withForwardLimitType(ForwardLimitTypeValue.NormallyOpen)
            .withForwardLimitEnable(true)
            .withReverseLimitType(ReverseLimitTypeValue.NormallyOpen)
            .withReverseLimitEnable(true);

    var horizontalFeedbackConfig =
        new FeedbackConfigs().withSensorToMechanismRatio(horizontalMotorRotationsPerMeter);
    var diagonalFeedbackConfig =
        new FeedbackConfigs().withSensorToMechanismRatio(diagonalMotorRotationsPerMeter);

    var motionMagicConfig = new MotionMagicConfigs();
    motionMagicConfig.MotionMagicAcceleration = 4.0;
    motionMagicConfig.MotionMagicCruiseVelocity = 1.0;
    motionMagicConfig.MotionMagicJerk = 10.0;

    var pidSlotConfig = new Slot0Configs();
    pidSlotConfig.kP = 57.991;
    pidSlotConfig.kI = 0.0;
    pidSlotConfig.kD = 0.0;
    pidSlotConfig.kS = 0.1507;
    pidSlotConfig.kV = 24.76;
    pidSlotConfig.kA = 0.35156;
    pidSlotConfig.kG = 0.09184;

    tryUntilOk(
        5,
        () ->
            horizontalMotor
                .getConfigurator()
                .apply(
                    new TalonFXConfiguration()
                        .withMotorOutput(motorOutputConfig)
                        .withCurrentLimits(currentLimitConfig)
                        .withHardwareLimitSwitch(limitSwitchConfig)
                        .withFeedback(horizontalFeedbackConfig)
                        .withMotionMagic(motionMagicConfig)
                        .withSlot0(pidSlotConfig)));

    tryUntilOk(5, () -> horizontalMotor.setNeutralMode(NeutralModeValue.Brake));

    tryUntilOk(
        5,
        () ->
            diagonalMotor
                .getConfigurator()
                .apply(
                    new TalonFXConfiguration()
                        .withMotorOutput(motorOutputConfig)
                        .withCurrentLimits(currentLimitConfig)
                        .withHardwareLimitSwitch(limitSwitchConfig)
                        .withFeedback(diagonalFeedbackConfig)
                        .withMotionMagic(motionMagicConfig)
                        .withSlot0(pidSlotConfig)));

    tryUntilOk(5, () -> diagonalMotor.setNeutralMode(NeutralModeValue.Brake));

    if (Phoenix6Util.phoenix6StickyFault) {
      // Its okay to leak this resource because this code will only run once and we
      // are already in a failure mode if this is hit
      new Alert(
              "Elevator motor (canid: " + horizontalMotorCanId + ") did not initialize correctly",
              AlertType.kError)
          .set(true);
    }
  }

  public void moveHorizontalOut() {
    if (isHomed) {
      // Create a Motion Magic request, voltage output
      final MotionMagicVoltage request = new MotionMagicVoltage(0);
      double meters = 0.2;
      // Set target position
      horizontalMotor.setControl(request.withPosition(meters));
    }
  }

  public void moveHorizontalIn() {
    if (isHomed) {
      // Create a Motion Magic request, voltage output
      final MotionMagicVoltage request = new MotionMagicVoltage(0);
      double meters = 0;
      // Set target position
      horizontalMotor.setControl(request.withPosition(meters));
    }
  }

  public void moveDiagonalOut() {
    if (isHomed) {
      // Create a Motion Magic request, voltage output
      final MotionMagicVoltage request = new MotionMagicVoltage(0);
      double meters = 0.2;
      // Set target position
      diagonalMotor.setControl(request.withPosition(meters));
    }
  }

  public void moveDiagonalIn() {
    if (isHomed) {
      // Create a Motion Magic request, voltage output
      final MotionMagicVoltage request = new MotionMagicVoltage(0);
      double meters = 0;
      // Set target position
      diagonalMotor.setControl(request.withPosition(meters));
    }
  }
}
