package frc.robot.subsystems.climber;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.util.Phoenix5Util.ifOk;
import static frc.robot.util.Phoenix5Util.phoenix5StickyFault;
import static frc.robot.util.Phoenix5Util.tryUntilOk;

import com.ctre.phoenix.motorcontrol.ControlMode;
import com.ctre.phoenix.motorcontrol.LimitSwitchNormal;
import com.ctre.phoenix.motorcontrol.LimitSwitchSource;
import com.ctre.phoenix.motorcontrol.NeutralMode;
import com.ctre.phoenix.motorcontrol.SupplyCurrentLimitConfiguration;
import com.ctre.phoenix.motorcontrol.can.TalonSRX;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Servo;

/** IO implementation for real SRX motor controller */
public class ClimberIOFalcon implements ClimberIO {
  private final TalonSRX climberMotor = new TalonSRX(ClimberConstants.climberCanId);
  private final Servo servoMotor = new Servo(ClimberConstants.servoChannel);

  @SuppressWarnings("resource")
  public ClimberIOFalcon() {
    // FIXME: This doesnt seem to do what I would expect
    servoMotor.setBoundsMicroseconds(
        // Set upper limit
        ClimberConstants.ratchetLocked,
        // Set default position
        ClimberConstants.ratchetLocked,
        ClimberConstants.ratchetLocked,
        ClimberConstants.ratchetLocked,
        // Set lower limit
        ClimberConstants.ratchetUnlocked);
    // Lock the ratchet
    setRatchet(RatchetState.Locked);

    phoenix5StickyFault = false;

    // Upload the configuration to the motor controller
    tryUntilOk(
        climberMotor,
        5,
        () -> {
          // TODO: Consider using configAllSettings() to avoid making multiple calls

          climberMotor.configFactoryDefault();
          climberMotor.configContinuousCurrentLimit(
              (int) ClimberConstants.maxStatorCurrent.in(Amps));
          climberMotor.enableCurrentLimit(true);
          climberMotor.configForwardLimitSwitchSource(
              LimitSwitchSource.FeedbackConnector, LimitSwitchNormal.NormallyOpen);
          climberMotor.configReverseLimitSwitchSource(
              LimitSwitchSource.FeedbackConnector, LimitSwitchNormal.NormallyOpen);
          climberMotor.configSupplyCurrentLimit(
              new SupplyCurrentLimitConfiguration(
                  true,
                  ClimberConstants.maxCurrent.in(Amps) / 4.0,
                  ClimberConstants.maxCurrent.in(Amps),
                  ClimberConstants.maxCurrentTime.in(Seconds)));

          climberMotor.setNeutralMode(NeutralMode.Brake);

          // intakeMotor.configAllSettings(TalonSRXConfiguration)
        });

    // Display an alert on the dash board if the motor controller returned an error
    if (phoenix5StickyFault) {
      // Its okay to leak this resource because this code will only run once and we
      // are already in a failure mode if this is hit
      new Alert("Climber motor did not initialize correctly", AlertType.kError).set(true);
    }
  }

  @Override
  public void updateInputs(ClimberIOInputs inputs) {
    phoenix5StickyFault = false;

    // Read the new data from the motor controller
    ifOk(
        climberMotor,
        climberMotor::getMotorOutputVoltage,
        (double value) -> inputs.appliedVolts = Volts.of(value));
    ifOk(
        climberMotor,
        climberMotor::getSupplyCurrent,
        (double value) -> inputs.currentSupplyAmps = Amps.of(value));
    ifOk(
        climberMotor,
        climberMotor::getStatorCurrent,
        (double value) -> inputs.currentStatorAmps = Amps.of(value));
    ifOk(
        climberMotor,
        climberMotor::isFwdLimitSwitchClosed,
        (Integer value) -> inputs.forwardLimitSwitch = value == 1);
    ifOk(
        climberMotor,
        climberMotor::isRevLimitSwitchClosed,
        (Integer value) -> inputs.reverseLimitSwitch = value == 1);

    inputs.connected = !phoenix5StickyFault;
  }

  /**
   * Runs the motor in open loop mode at the specified voltage
   *
   * @param output The voltage to run the motor at
   */
  @Override
  public void setOpenLoop(Voltage output) {
    climberMotor.set(ControlMode.PercentOutput, output.in(Units.Volts) / 12.0);
  }

  @Override
  public void setRatchet(RatchetState state) {
    servoMotor.set(state == RatchetState.Locked ? 1.0 : 0.0);
  }
}
