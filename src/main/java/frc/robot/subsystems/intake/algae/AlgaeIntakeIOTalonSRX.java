package frc.robot.subsystems.intake.algae;

import static edu.wpi.first.units.Units.*;
import static frc.robot.util.Phoenix5Util.ifOk;
import static frc.robot.util.Phoenix5Util.phoenix5StickyFault;
import static frc.robot.util.Phoenix5Util.tryUntilOk;

import com.ctre.phoenix.motorcontrol.ControlMode;
import com.ctre.phoenix.motorcontrol.NeutralMode;
import com.ctre.phoenix.motorcontrol.SupplyCurrentLimitConfiguration;
import com.ctre.phoenix.motorcontrol.can.TalonSRX;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;

/** IO implementation for real SRX motor controller */
public class AlgaeIntakeIOTalonSRX implements AlgaeIntakeIO {
  private final TalonSRX intakeMotor;
  private final AlgaeIntakeConstants.Position position;

  @SuppressWarnings("resource")
  public AlgaeIntakeIOTalonSRX(AlgaeIntakeConstants.Position position) {
    this.position = position;

    intakeMotor = new TalonSRX(this.position.canid());

    phoenix5StickyFault = false;

    // Upload the configuration to the motor controller
    tryUntilOk(
        intakeMotor,
        5,
        () -> {
          // todo: Consider using configAllSettings() to avoid making multiple calls

          intakeMotor.configFactoryDefault();
          // Do we want to cast like this?
          intakeMotor.configContinuousCurrentLimit(
              (int) AlgaeIntakeConstants.maxStatorCurrent.in(Amps));
          intakeMotor.enableCurrentLimit(true);
          intakeMotor.configSupplyCurrentLimit(
              new SupplyCurrentLimitConfiguration(
                  true,
                  AlgaeIntakeConstants.maxCurrent.div(4.0).in(Amps),
                  AlgaeIntakeConstants.maxCurrent.in(Amps),
                  AlgaeIntakeConstants.maxCurrentTime.in(Seconds)));

          intakeMotor.setNeutralMode(NeutralMode.Brake);
          intakeMotor.setInverted(this.position.inverted());

          // intakeMotor.configAllSettings(TalonSRXConfiguration)
        });

    // Display an alert on the dash board if the motor controller returned an error
    if (phoenix5StickyFault) {
      // Its okay to leak this resource because this code will only run once and we
      // are already in a failure mode if this is hit
      new Alert(
              "Algae intake motor "
                  + this.position
                  + " (canid: "
                  + this.position.canid()
                  + ") did not initialize correctly",
              AlertType.kError)
          .set(true);
    }
  }

  @Override
  public void updateInputs(AlgaeIntakeIOInputs inputs) {
    phoenix5StickyFault = false;

    // Read the new data from the motor controller
    ifOk(
        intakeMotor,
        intakeMotor::getSelectedSensorPosition,
        (double value) -> inputs.position = Radian.of(value));
    ifOk(
        intakeMotor,
        intakeMotor::getSelectedSensorVelocity,
        (double value) -> inputs.velocity = RadiansPerSecond.of(value));
    ifOk(
        intakeMotor,
        intakeMotor::getMotorOutputVoltage,
        (double value) -> inputs.appliedVolts = Volt.of(value));
    ifOk(
        intakeMotor,
        intakeMotor::getSupplyCurrent,
        (double value) -> inputs.currentSupplyAmps = Amp.of(value));
    ifOk(
        intakeMotor,
        intakeMotor::getStatorCurrent,
        (double value) -> inputs.currentStatorAmps = Amp.of(value));

    inputs.connected = !phoenix5StickyFault;
  }

  /**
   * Runs the motor in open loop mode at the specified voltage
   *
   * @param output The voltage to run the motor at
   */
  @Override
  public void setOpenLoop(Voltage output) {
    intakeMotor.set(ControlMode.PercentOutput, output.in(Volts) / 12.0);
  }
}
