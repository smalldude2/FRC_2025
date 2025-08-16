package frc.robot.subsystems.siblingClimber;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
// import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.motors.MotorSparkMax;
import frc.robot.util.SubsystemDM;

public class SiblingClimber extends SubsystemDM {
  // DigitalInput limitSwitch = new
  // DigitalInput(SiblingClimberConstants.limitSwitchPort);
  ClimberPresenceSensor presenceSensor = new ClimberPresenceSensor();

  MotorSparkMax intakeMotor =
      new MotorSparkMax(getName(), SiblingClimberConstants.intakeMotorCanID, 0, null, true, false);
  MotorSparkMax tiltMotor =
      new MotorSparkMax(getName(), SiblingClimberConstants.tiltMotorCanID, 0, null, true, false);

  public SiblingClimber() {
    tiltMotor.setMaxMotionPositionParameters(100, 100, 0.1);
    intakeMotor.setBrakeMode(true);
    tiltMotor.setBrakeMode(true);
  }

  private void extend() {
    tiltMotor.setSpeed(SiblingClimberConstants.tiltForward);
    // tiltMotor.setPosMotionMagic(0); adjust this value
  }

  private void retract() {
    tiltMotor.setSpeed(SiblingClimberConstants.tiltBack);
    // tiltMotor.setPosMotionMagic(0); adjust this value
  }

  private void intake() {
    intakeMotor.setSpeed(SiblingClimberConstants.IntakePower);
  }

  private void stopMotor(MotorSparkMax motor) {
    motor.setSpeed(0);
  }

  private boolean isForwardLimitSwitchTriggered() {
    return tiltMotor.getForwardLimitSwitch();
    // return true; // For testing purposes
  }

  private boolean isReverseLimitSwitchTriggered() {
    return tiltMotor.getReverseLimitSwitch();
    // return true; // For testing purposes
  }

  // public boolean isLimitSwitchTriggered() {
  // return limitSwitch.get();
  // // Use this if using a port intead of connecting to motor
  // }

  public enum State {
    EXTENDING,
    INTAKING,
    RETRACTING,
    IDLE
  }

  public int targetTiltPosition = 0;

  public State state = State.IDLE;

  public void periodic() {
    presenceSensor.updateInputs();
    SmartDashboard.putString("Clm State", state.toString());

    switch (state) {
      case EXTENDING:
        if (isForwardLimitSwitchTriggered()) {
          stopMotor(tiltMotor);
          state = State.IDLE;
        }
        break;

      case RETRACTING:
        if (isReverseLimitSwitchTriggered()) {
          stopMotor(tiltMotor);
          state = State.IDLE;
        }
        break;

      case INTAKING:
        if (presenceSensor.cagePresent) {
          stopMotor(intakeMotor);
          state = State.IDLE;
        }
        break;

      case IDLE:
        break;
    }
  }

  public void extendClimber() {
    extend();

    state = State.EXTENDING;
  }

  public void retractClimber() {
    retract();

    state = State.RETRACTING;
  }

  public void intakeClimber() {
    intake();

    state = State.INTAKING;
  }

  public Command ExtendClimberCommand() {
    return run(() -> extendClimber()).until(() -> state == State.IDLE);
  }

  public Command RetractClimberCommand() {
    return run(() -> retractClimber()).until(() -> state == State.IDLE);
  }

  public Command IntakeClimberCommand() {
    return run(() -> intakeClimber()).until(() -> state == State.IDLE);
  }
}
