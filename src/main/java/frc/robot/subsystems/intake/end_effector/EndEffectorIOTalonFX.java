package frc.robot.subsystems.intake.end_effector;

import static edu.wpi.first.units.Units.*;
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
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;

/** IO implementation for real Falcon motor + can coder */
public class EndEffectorIOTalonFX implements EndEffectorIO {
  private final TalonFX endEffectorMotor = new TalonFX(EndEffectorConstants.endEffectorMotorCanId);
  private final CANcoder canCoder = new CANcoder(EndEffectorConstants.endEffectorCanCoderCanId);
  private final boolean useInternalEncoder = false;

  private long positionSetpointCounter = 0;

  @SuppressWarnings("resource")
  public EndEffectorIOTalonFX() {
    // Config Direction
    var motorOutputConfig =
        new MotorOutputConfigs().withInverted(InvertedValue.CounterClockwise_Positive);

    // Config Current Limits
    var currentLimitConfig =
        new CurrentLimitsConfigs()
            .withSupplyCurrentLimit(EndEffectorConstants.maxCurrent)
            .withSupplyCurrentLowerLimit(EndEffectorConstants.maxCurrent.div(4.0))
            .withSupplyCurrentLimitEnable(true)
            .withSupplyCurrentLowerTime(EndEffectorConstants.maxCurrentTime)
            .withStatorCurrentLimit(EndEffectorConstants.maxStatorCurrent)
            .withStatorCurrentLimitEnable(true);

    // Config Internal Encoder and Cancoder
    FeedbackConfigs feedbackConfig;
    if (!useInternalEncoder) {
      feedbackConfig =
          new FeedbackConfigs()
              .withSensorToMechanismRatio(1.0)
              .withRotorToSensorRatio(EndEffectorConstants.gearRatio)
              .withRemoteCANcoder(canCoder);
    } else {
      feedbackConfig =
          new FeedbackConfigs()
              .withSensorToMechanismRatio(EndEffectorConstants.gearRatio)
              .withRotorToSensorRatio(1.0);
    }

    // Config Motion Profile
    // This limits the max velocity, acceleration and jerk when moving
    // the end effector
    var motionMagicConfig = new MotionMagicConfigs();
    motionMagicConfig.MotionMagicCruiseVelocity = 1.0;
    motionMagicConfig.MotionMagicAcceleration = 2.0;
    motionMagicConfig.MotionMagicJerk = 4.0;
    motionMagicConfig.MotionMagicJerk =
        EndEffectorConstants.jerkLimit.in(RotationsPerSecondPerSecond.per(Second));
    motionMagicConfig.MotionMagicAcceleration =
        EndEffectorConstants.accelerationLimit.in(RotationsPerSecondPerSecond);
    motionMagicConfig.MotionMagicCruiseVelocity =
        EndEffectorConstants.velocityLimit.in(RotationsPerSecond);

    // Config PID Controller and Feedforwards
    // // Fit with gravity (0.77216 accel R^2, 1.9658 accel RMSE, 0.84223 velo R^2,
    // 0.089563 velo RMSE)
    // var pidSlotConfig = new
    // Slot0Configs().withGravityType(GravityTypeValue.Arm_Cosine);
    // pidSlotConfig.kP = 2.3854; // Correction proportional to error
    // pidSlotConfig.kI = 0.0; // Correction proportional to the sum of all error
    // pidSlotConfig.kD = 0.0; // Correction proportional to change in error
    // pidSlotConfig.kS = 0.358; // Feedforward proportional to static friction
    // pidSlotConfig.kV = 6.0562; // Feedforward proportional to velocity
    // pidSlotConfig.kA = 0.13999; // Feedforward proportional to acceleration
    // pidSlotConfig.kG = 0.39967; // Feedforward proportional to gravity

    // Fit without gravity (0.83725 accel R^2, 1.8082 accel RMSE, 0.82543 velo R^2,
    // 0.099101 velo RMSE)
    var pidSlotConfig = new Slot0Configs();
    pidSlotConfig.kP = EndEffectorConstants.kP * Math.PI * 2.0;
    pidSlotConfig.kI = EndEffectorConstants.kI * Math.PI * 2.0;
    pidSlotConfig.kD = EndEffectorConstants.kD * Math.PI * 2.0;
    pidSlotConfig.kS = EndEffectorConstants.kS;
    pidSlotConfig.kV = EndEffectorConstants.kV * Math.PI * 2.0;
    pidSlotConfig.kA = EndEffectorConstants.kA * Math.PI * 2.0;
    pidSlotConfig.kG = EndEffectorConstants.kG;
    pidSlotConfig.GravityType = GravityTypeValue.Arm_Cosine;

    phoenix6StickyFault = false;

    // Upload the configuration to the motor controller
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

    // Enable break mode
    tryUntilOk(5, () -> endEffectorMotor.setNeutralMode(NeutralModeValue.Brake));

    // Display an alert on the dash board if the motor controller returned an error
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

  @Override
  public void updateInputs(EndEffectorIOInputs inputs) {
    phoenix6StickyFault = false;

    // Read the new data from the motor controller
    ifOk(
        endEffectorMotor::getPosition,
        (Angle value) -> inputs.position = value.plus(EndEffectorConstants.positionOffset));
    ifOk(
        endEffectorMotor::getRotorPosition,
        (Angle value) ->
            inputs.positionMotorAdjusted =
                value
                    .div(EndEffectorConstants.gearRatio)
                    .plus(EndEffectorConstants.positionOffset));
    ifOk(
        endEffectorMotor::getRotorPosition,
        (Angle value) -> inputs.positionMotorDirect = value.div(EndEffectorConstants.gearRatio));
    ifOk(endEffectorMotor::getVelocity, (AngularVelocity value) -> inputs.velocity = value);
    ifOk(
        endEffectorMotor::getRotorVelocity,
        (AngularVelocity value) ->
            inputs.velocityInternalEncoder = value.div(EndEffectorConstants.gearRatio));
    ifOk(
        canCoder::getPosition,
        (Angle value) ->
            inputs.positionCancoderAdjusted = value.plus(EndEffectorConstants.positionOffset));
    ifOk(canCoder::getPosition, (Angle value) -> inputs.positionCancoderDirect = value);
    ifOk(canCoder::getVelocity, (AngularVelocity value) -> inputs.velocityCancoderDirect = value);
    ifOk(endEffectorMotor::getMotorVoltage, (Voltage value) -> inputs.appliedVolts = value);
    ifOk(endEffectorMotor::getSupplyCurrent, (Current value) -> inputs.currentSupplyAmps = value);
    ifOk(endEffectorMotor::getStatorCurrent, (Current value) -> inputs.currentStatorAmps = value);

    inputs.positionSetpointCounter = positionSetpointCounter;

    inputs.connected = !phoenix6StickyFault;
  }

  /**
   * Uses a "motion magic" (smooth) motion profile to move the end effector towards the target angle
   *
   * @param angle The new target angle
   */
  @Override
  public void setAngle(Angle angle) {
    if (useInternalEncoder) {
      throw new RuntimeException(
          "Tried to use EndEffectorIOFalcon#setAngle whilst absolute is disabled");
    }

    // Create a Motion Magic request, voltage output
    MotionMagicVoltage request =
        new MotionMagicVoltage(angle.minus(EndEffectorConstants.positionOffset).in(Rotations));

    // Set target position
    endEffectorMotor.setControl(request);

    positionSetpointCounter++;
  }

  /**
   * Runs the motor in open loop mode at the specified voltage
   *
   * <p>Recommenced to be used with software limits (except when homing)
   *
   * @param output The voltage to run the motor at
   * @see #enableOpenLoopSoftwareLimitSwitches()
   * @see #disableOpenLoopSoftwareLimitSwitches()
   */
  @Override
  public void setOpenLoop(Voltage output) {
    endEffectorMotor.setVoltage(output.in(Volts));
  }

  /**
   * Enables software limits to stop the motor significantly before hitting the physical stop
   *
   * <p>This is intended to be used only in open loop mode
   *
   * @see #setOpenLoop(Voltage)
   */
  public void enableOpenLoopSoftwareLimitSwitches() {
    endEffectorMotor
        .getConfigurator()
        .apply(
            new SoftwareLimitSwitchConfigs()
                .withForwardSoftLimitEnable(true)
                .withForwardSoftLimitThreshold(
                    EndEffectorConstants.topLimit
                            .minus(EndEffectorConstants.positionOffset)
                            .in(Rotations)
                        - 0.05)
                .withReverseSoftLimitEnable(true)
                .withReverseSoftLimitThreshold(
                    EndEffectorConstants.bottomLimit
                            .minus(EndEffectorConstants.positionOffset)
                            .in(Rotations)
                        + 0.05));
  }

  /**
   * Disables software limits to stop the motor significantly before hitting the physical stop
   *
   * <p>This is intended to be used only in open loop mode
   *
   * @see #setOpenLoop(Voltage)
   */
  public void disableOpenLoopSoftwareLimitSwitches() {
    endEffectorMotor
        .getConfigurator()
        .apply(
            new SoftwareLimitSwitchConfigs()
                .withForwardSoftLimitEnable(false)
                .withReverseSoftLimitEnable(false));
  }
}
