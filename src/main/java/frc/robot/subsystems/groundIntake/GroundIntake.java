package frc.robot.subsystems.groundIntake;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.motors.MotorFlex;
import frc.robot.util.SubsystemDM;

public class GroundIntake extends SubsystemDM {

  DigitalInput limitSwitch = new DigitalInput(2);

  MotorFlex tiltMotor =
      new MotorFlex(getName(), GroundIntakeConstants.tiltMotorCanId, -1, null, true);
  MotorFlex driveMotor =
      new MotorFlex(getName(), GroundIntakeConstants.driveMotorCanId, -2, null, true);

  public GroundIntake() {
    tiltMotor.setMaxMotionPositionParameters(100, 100, 0.1);

    // Set the intial values for the isExtended and isHomed variables
    // These variables change later in the state machine
    isExtended = isForwardLimitSwitchTriggered();
    isHomed = isReverseLimitSwitchTriggered();
  }

  // Drive Motor Methods
  public void intake() {
    driveMotor.setSpeed(GroundIntakeConstants.IntakePower);
    driveMotor.setBrakeMode(true);
  }

  public void stopIntake() {
    driveMotor.setSpeed(0);
    // indexMotor.setSpeed(0);
  }

  // Tilt Motor Methods
  public void tiltForward() {
    // tiltMotor.setMagicPositon(10);
    tiltMotor.setSpeed(0.07);
  }

  public void tiltBack() {
    tiltMotor.setSpeed(GroundIntakeConstants.tiltBack);
  }

  public void stopTilt() {
    tiltMotor.setSpeed(0);
  }

  public void goToZero() {
    // tiltMotor.setPos(0);
  }

  public boolean isForwardLimitSwitchTriggered() {
    return tiltMotor.getForwardLimitSwitch();
    // return true; // For testing purposes
  }

  public boolean isReverseLimitSwitchTriggered() {
    return tiltMotor.getReverseLimitSwitch();
    // return true; // For testing purposes
  }

  // TODO: crash out
  // TODO: Keep track of past tense states in a different enum, when its not moving we should always
  // be in idle
  public enum State {
    HOMING,
    HOMED,
    FAILED_HOME,
    EXTENDING,
    EXTENDED,
    RETRACTING,
    RETRACTED,
    FAILED_EXTEND,
    IDLE
  }

  private int homingDuration = 400;
  private int extendingDuration = 300;

  boolean isHoming = false;
  boolean isExtending = false;
  boolean isRetracting = false;

  public boolean isHomed;
  public boolean isExtended;

  public int targetTiltPosition = 0;

  public State state = State.IDLE;

  @Override
  public void periodic() {
    SmartDashboard.putString("Inst", state.toString());
    SmartDashboard.putNumber("Inenc", tiltMotor.getPos());
    SmartDashboard.putNumber("HomingDuration", homingDuration);
    SmartDashboard.putBoolean("Forward", tiltMotor.getForwardLimitSwitch());
    SmartDashboard.putBoolean("Backward", tiltMotor.getReverseLimitSwitch());

    if (state == State.HOMING) {
      // Maybe presence sensor check here? Assuming we don't want to home with a coral
      tiltBack();
      homingDuration--;

      if (isReverseLimitSwitchTriggered()) {
        stopTilt();
        state = State.HOMED;

      } else if (homingDuration <= 0) {
        stopTilt();
        state = State.FAILED_HOME;
      }

    } else if (state == State.HOMED) {
      tiltMotor.setEncoderPosition(0);
      // tiltMotor.setPos(0);

      isHomed = true;
      isExtended = false;
      state = State.IDLE;

    } else if (state == State.FAILED_HOME) {
      System.out.println("Failed to Home. Try again.");
      stopTilt();
      state = State.IDLE;

    } else if (state == State.EXTENDING) {
      extendingDuration--;
      tiltForward();

      if (isForwardLimitSwitchTriggered()) {
        stopTilt();
        System.out.println("Forward limit switch triggered.");
        isExtended = true;
        state = State.IDLE;

      } else if (tiltMotor.getPos() > targetTiltPosition) { // output is input * 15:1 * 5:2
        stopTilt();
        System.out.println("Target position reached.");
        state = State.EXTENDED;

        // } else if (extendingDuration <= 0) {
        //   stopTilt();
        //   System.out.println("Extending end.");
        //   state = State.EXTENDED;

      } else if (extendingDuration <= 0) {
        stopTilt();
        System.out.println("Extending timed out.");
        state = State.FAILED_EXTEND;
      }

    } else if (state == State.EXTENDED) {
      isExtended = true;
      stopTilt();

      state = State.IDLE;

    } else if (state == State.FAILED_EXTEND) {

      if (isForwardLimitSwitchTriggered()) {
        System.out.println("Failed extend. Intake already extended.");
        state = State.EXTENDED;
      } else {
        System.out.println("Failed to extend.");
        isExtended = false;
        state = State.IDLE;
      }

    } else if (state == State.RETRACTING) {
      // goToZero(); // commented out to just zero it
      tiltMotor.setEncoderPosition(0);

      if (tiltMotor.getPos() < 0.05) {
        state = State.RETRACTED;
        System.out.println("Successfully retracted.");

      } else if (isReverseLimitSwitchTriggered()) {
        stopTilt();
        state = State.HOMED;
        System.out.println("Rear LimitSwitch Triggered, Home Reset.");
      }

    } else if (state == State.RETRACTED) {
      // tiltMotor.setEncoderPosition(0);
      state = State.IDLE;

    } else if (state == State.IDLE) {
      stopTilt();
    }
  }

  public void homeGroundIntake() {
    tiltMotor.maxVelocity = 0;

    if (!isHoming) {
      state = State.HOMING;
      isHoming = true;
      homingDuration = 400;
    }
  }

  public void extend() {
    tiltMotor.maxVelocity = 0;

    if (!isExtending) {
      tiltMotor.setBrakeMode(true);
      extendingDuration = 300;

      if (!isExtended) {
        state = State.EXTENDING;
      } else if (isExtended) {
        state = State.FAILED_EXTEND;
      }

      isExtending = true;
    }
  }

  public void retract() {
    tiltMotor.maxVelocity = 0;

    if (!isRetracting) {
      isRetracting = true;
      state = State.RETRACTING;
    }
  }

  public void finishHoming() {
    isHoming = false;
  }

  public void finishExtending() {
    tiltMotor.setBrakeMode(false);
    isExtending = false;
  }

  public void finishRetracting() {
    isRetracting = false;
  }

  public Command IntakeCoralCommand() {
    return startEnd(this::intake, this::stopIntake).withTimeout(1);
  }

  public Command HomeIntakeCommand() {
    return startEnd(this::homeGroundIntake, this::finishHoming).withTimeout(4);
  }

  public Command ExtendIntakeCommand(int inputPosition) {
    targetTiltPosition = inputPosition;
    return startEnd(this::extend, this::finishExtending).withTimeout(4);
  }

  public Command RetractIntakeCommand() {
    return startEnd(this::retract, this::finishRetracting).withTimeout(4);
  }
}
