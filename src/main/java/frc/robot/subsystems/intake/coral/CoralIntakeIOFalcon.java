package frc.robot.subsystems.intake.coral;

import static edu.wpi.first.units.Units.*;
import static frc.robot.util.Phoenix5Util.ifOk;
import static frc.robot.util.Phoenix5Util.phoenix5StickyFault;
import static frc.robot.util.Phoenix5Util.tryUntilOk;

import com.ctre.phoenix.motorcontrol.ControlMode;
import com.ctre.phoenix.motorcontrol.FeedbackDevice;
import com.ctre.phoenix.motorcontrol.NeutralMode;
import com.ctre.phoenix.motorcontrol.SupplyCurrentLimitConfiguration;
import com.ctre.phoenix.motorcontrol.can.TalonSRX;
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
          intakeMotor.configContinuousCurrentLimit(
              ((int) CoralIntakeConstants.maxStatorCurrent.in(Amps)));
          intakeMotor.enableCurrentLimit(true);
          intakeMotor.configSupplyCurrentLimit(
              new SupplyCurrentLimitConfiguration(
                  true,
                  CoralIntakeConstants.maxCurrent.div(4.0).in(Amps),
                  CoralIntakeConstants.maxCurrent.in(Amps),
                  CoralIntakeConstants.maxCurrentTime.in(Seconds)));

          intakeMotor.setNeutralMode(NeutralMode.Brake);
          intakeMotor.configSelectedFeedbackSensor(FeedbackDevice.QuadEncoder);
          intakeMotor.setSensorPhase(true);
          intakeMotor.setInverted(this.position.inverted());

          // Volts/rad -> 1023 * duty cycle / encoder count
          intakeMotor.config_kP(
              0,
              CoralIntakeConstants.kP
                  * (2.0 * Math.PI)
                  / CoralIntakeConstants.countsPerRev
                  / 12.0
                  * 1023.0);
          intakeMotor.config_kI(
              0,
              CoralIntakeConstants.kI
                  * (2.0 * Math.PI)
                  / CoralIntakeConstants.countsPerRev
                  / 12.0
                  * 1023.0);
          intakeMotor.config_kD(
              0,
              CoralIntakeConstants.kD
                  * (2.0 * Math.PI)
                  / CoralIntakeConstants.countsPerRev
                  / 12.0
                  * 1023.0);

          // Volts/(rad/s) -> 1023 * duty cycle / (encoder count/100ms)
          intakeMotor.config_kF(
              0,
              CoralIntakeConstants.kV
                  * (2.0 * Math.PI)
                  / CoralIntakeConstants.countsPerRev
                  / 12.0
                  * 1023.0
                  * 10.0);

          // intakeMotor.configAllSettings(TalonSRXConfiguration)
        });

    // Display an alert on the dash board if the motor controller returned an error
    if (phoenix5StickyFault) {
      // Its okay to leak this resource because this code will only run once and we
      // are already in a failure mode if this is hit
      new Alert(
              "Coral intake motor "
                  + this.position
                  + " (canid: "
                  + this.position.canid()
                  + ") did not initialize correctly",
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
        (double value) ->
            inputs.position = Rotations.of(value / CoralIntakeConstants.countsPerRev));
    ifOk(
        intakeMotor,
        intakeMotor::getSelectedSensorVelocity,
        // The `* 10` is because the velocity from the motor controller is in encoder
        // counts per 100ms
        (double value) ->
            inputs.velocity =
                RotationsPerSecond.of(value / CoralIntakeConstants.countsPerRev * 10));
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
    intakeMotor.set(ControlMode.PercentOutput, output.in(Volts) / intakeMotor.getBusVoltage());
  }

  @Override
  public void advanceBy(Distance len) {
    double encoderPosition = intakeMotor.getSelectedSensorPosition();

    double encoderDelta =
        len.div(CoralIntakeConstants.compressedWheelCircumference)
            .times(CoralIntakeConstants.countsPerRev)
            .in(Value);

    lastClosedLoopSetpoint = encoderPosition + encoderDelta;
    intakeMotor.set(ControlMode.MotionMagic, lastClosedLoopSetpoint);
  }
}
