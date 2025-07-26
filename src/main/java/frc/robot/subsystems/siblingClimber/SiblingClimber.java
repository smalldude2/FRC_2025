package frc.robot.subsystems.siblingClimber;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
// import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.motors.MotorSparkMax;
import frc.robot.util.Log;
import frc.robot.util.SubsystemDM;

public class SiblingClimber extends SubsystemDM {
  // DigitalInput limitSwitch = new DigitalInput(SiblingClimberConstants.limitSwitchPort);
  ClimberPresenceSensor presenceSensor = ClimberPresenceSensor.getInstance();

  MotorSparkMax intakeMotor =
      new MotorSparkMax(getName(), SiblingClimberConstants.intakeMotorCanID, 0, null, true, false);
  MotorSparkMax tiltMotor =
      new MotorSparkMax(getName(), SiblingClimberConstants.tiltMotorCanID, 0, null, true, false);

  public SiblingClimber() {
    tiltMotor.setMaxMotionPositionParameters(100, 100, 0.1);
    intakeMotor.setBrakeMode(true);
    tiltMotor.setBrakeMode(true);
  }

  public void extend() {
    tiltMotor.setSpeed(SiblingClimberConstants.tiltForward);
    // tiltMotor.setPosMotionMagic(0); adjust this value
  }

  public void retract() {
    tiltMotor.setSpeed(SiblingClimberConstants.tiltBack);
    // tiltMotor.setPosMotionMagic(0); adjust this value
  }

  public void intake() {
    intakeMotor.setSpeed(SiblingClimberConstants.IntakePower);
  }

  public void eject() {
    intakeMotor.setSpeed(SiblingClimberConstants.EjectPower);
  }

  public void stopIntake() {
    intakeMotor.setSpeed(0);
  }

  public void stopTilt() {
    tiltMotor.setSpeed(0);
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
  //   return limitSwitch.get();
  //   // Use this if using a port intead of connecting to motor
  // }

  public enum State {
    EXTENDING,
    EXTENDED,
    FAILED_EXTEND,
    RETRACTING,
    RETRACTED,
    FAILED_RETRACT,
    INTAKED,
    INTAKING,
    FAILED_INTAKE,
    IDLE
  }

  private int retractingDuration = 150;
  private int extendingDuration = 150;
  private int intakingDuration = 150;

  public boolean isRetracted = false;
  public boolean isExtended = false;
  public boolean isIntaked = false;

  boolean isIntaking = false;
  boolean isExtending = false;
  boolean isRetracting = false;

  public int targetTiltPosition = 0;

  public State state = State.IDLE;

  public void periodic() {
    presenceSensor.updateInputs(presenceSensor);
    SmartDashboard.putString("Clm State", state.toString());

    switch (state) {
      case EXTENDING:
        extend();
        extendingDuration--;

        if (isForwardLimitSwitchTriggered()) {
          isExtended = true;
          stopTilt();
          state = State.EXTENDED;

        } else if (extendingDuration < 0) {
          isExtended = false;
          stopTilt();
          state = State.FAILED_EXTEND;
        }
        break;

      case EXTENDED:
        stopTilt();
        state = State.IDLE;
        break;

      case FAILED_EXTEND:
        stopTilt();
        Log.logf("Climber extend duration timed out.");
        state = State.IDLE;

        if (isExtended) {
          Log.logf("Climber is extended already.");
          state = State.IDLE;
        }
        break;

      case RETRACTING:
        retract();
        retractingDuration--;

        if (isReverseLimitSwitchTriggered()) {
          isRetracted = true;
          stopTilt();
          state = State.RETRACTED;

        } else if (retractingDuration < 0) {
          isRetracted = false;
          stopTilt();
          state = State.FAILED_RETRACT;
        }
        break;

      case RETRACTED:
        stopTilt();
        tiltMotor.setEncoderPosition(0);
        state = State.IDLE;
        break;

      case FAILED_RETRACT:
        stopTilt();
        Log.logf("Climber retract duration timed out.");
        state = State.IDLE;

        if (isRetracted) {
          Log.logf("Climber is retracted already.");
          state = State.IDLE;
        }
        break;

      case INTAKING:
        intake();
        intakingDuration--;

        if (presenceSensor.cagePresent) {
          stopIntake();
          isIntaked = true;
          state = State.INTAKED;

        } else if (intakingDuration < 0) {
          stopIntake();
          isIntaked = false;
          state = State.FAILED_INTAKE;
        }
        break;

      case INTAKED:
        stopTilt();
        isIntaked = true;
        state = State.IDLE;
        break;

      case FAILED_INTAKE:
        stopTilt();
        Log.logf("Climber intake duration timed out.");
        state = State.IDLE;

        if (isIntaked) {
          Log.logf("Climber is already attached to cage.");
          state = State.IDLE;
        }
        break;

      case IDLE:
        break;
    }
  }

  public void extendClimber() {
    if (!isExtending) {
      state = State.EXTENDING;
      isExtending = true;
      extendingDuration = 150;

    } else if (isExtended) {
      state = State.FAILED_EXTEND;
    }
  }

  public void retractClimber() {
    if (!isRetracting) {
      state = State.RETRACTING;
      retractingDuration = 150;
      isRetracting = true;

    } else if (isRetracted) {
      state = State.FAILED_RETRACT;
    }
  }

  public void intakeClimber() {
    if (!isIntaking) {
      state = State.INTAKING;
      isIntaking = true;
      intakingDuration = 150;

    } else if (isIntaked) {
      state = State.FAILED_INTAKE;
    }
  }

  public void finishExtending() {
    isExtending = false;
  }

  public void finishRetracting() {
    isRetracting = false;
  }

  public void finishIntaking() {
    state = State.IDLE;
    isIntaking = false;
    stopIntake();
  }

  public Command ExtendClimberCommand() {
    return startEnd(this::extendClimber, this::finishExtending).withTimeout(4);
  }

  public Command RetractClimberCommand() {
    return startEnd(this::retractClimber, this::finishRetracting).withTimeout(4);
  }

  public Command IntakeClimberCommand() {
    return startEnd(this::intakeClimber, this::finishIntaking).withTimeout(4);
  }
}
