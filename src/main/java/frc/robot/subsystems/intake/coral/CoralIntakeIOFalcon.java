package frc.robot.subsystems.intake.coral;

import static frc.robot.util.Phoenix5Util.ifOk;
import static frc.robot.util.Phoenix5Util.phoenix5StickyFault;
import static frc.robot.util.Phoenix5Util.tryUntilOk;

import com.ctre.phoenix.motorcontrol.ControlMode;
import com.ctre.phoenix.motorcontrol.FeedbackDevice;
import com.ctre.phoenix.motorcontrol.NeutralMode;
import com.ctre.phoenix.motorcontrol.SupplyCurrentLimitConfiguration;
import com.ctre.phoenix.motorcontrol.can.TalonSRX;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;

/** IO implementation for real SRX motor controller */
public class CoralIntakeIOFalcon implements CoralIntakeIO {
  private final TalonSRX intakeMotor;
  private final CoralIntakeConstants.Position position;

  private double lastClosedLoopSetpoint = 0.0;

  @SuppressWarnings("resource")
  public CoralIntakeIOFalcon(CoralIntakeConstants.Position position) {
    this.position = position;

    intakeMotor = new TalonSRX(this.position.canid());

    phoenix5StickyFault = false;

    // Upload the configuration to the motor controller
    tryUntilOk(
        intakeMotor,
        5,
        () -> {
          // TODO: Consider using configAllSettings() to avoid making multiple calls
          // TODO: Motion magic and sysid for coral intake

          intakeMotor.configFactoryDefault();
          intakeMotor.configContinuousCurrentLimit(CoralIntakeConstants.maxStatorCurrent);
          intakeMotor.enableCurrentLimit(true);
          intakeMotor.configSupplyCurrentLimit(
              new SupplyCurrentLimitConfiguration(
                  true,
                  CoralIntakeConstants.maxCurrent / 4.0,
                  CoralIntakeConstants.maxCurrent,
                  CoralIntakeConstants.maxCurrentTime));

          intakeMotor.setNeutralMode(NeutralMode.Brake);
          intakeMotor.setInverted(position.inverted());

          // intakeMotor.setSensorPhase(???);
          intakeMotor.configSelectedFeedbackSensor(FeedbackDevice.QuadEncoder);

          // intakeMotor.configAllSettings(TalonSRXConfiguration)
        });

    // Display an alert on the dash board if the motor controller returned an error
    if (phoenix5StickyFault) {
      // Its okay to leak this resource because this code will only run once and we
      // are already in a failure mode if this is hit
      new Alert(
              "Coral intake motor (canid: " + position.canid() + ") did not initialize correctly",
              AlertType.kError)
          .set(true);
    }
  }

  @Override
  public void updateInputs(CoralIntakeIOInputs inputs) {
    phoenix5StickyFault = false;

    // Read the new data from the motor controller
    ifOk(
        intakeMotor,
        intakeMotor::getSelectedSensorPosition,
        (double value) -> inputs.position = value);
    ifOk(
        intakeMotor,
        intakeMotor::getSelectedSensorVelocity,
        (double value) -> inputs.velocity = value);
    ifOk(
        intakeMotor,
        intakeMotor::getMotorOutputVoltage,
        (double value) -> inputs.appliedVolts = value);
    ifOk(
        intakeMotor,
        intakeMotor::getSupplyCurrent,
        (double value) -> inputs.currentSupplyAmps = value);
    ifOk(
        intakeMotor,
        intakeMotor::getStatorCurrent,
        (double value) -> inputs.currentStatorAmps = value);
    inputs.lastPositionSetpoint = lastClosedLoopSetpoint;

    inputs.connected = !phoenix5StickyFault;
  }

  /**
   * Runs the motor in open loop mode at the specified voltage
   *
   * @param output The voltage to run the motor at
   */
  @Override
  public void setOpenLoop(Voltage output) {
    intakeMotor.set(
        ControlMode.PercentOutput, output.in(Units.Volts) / intakeMotor.getBusVoltage());
  }

  @Override
  public void advanceBy(Distance len) {
    double encoderPosition = intakeMotor.getSelectedSensorPosition();

    double encoderDelta =
        len.div(CoralIntakeConstants.compressedWheelCircumference)
            .times(CoralIntakeConstants.countsPerRev)
            .in(Units.Value);

    lastClosedLoopSetpoint = encoderPosition + encoderDelta;
    intakeMotor.set(ControlMode.MotionMagic, lastClosedLoopSetpoint);
  }
}
