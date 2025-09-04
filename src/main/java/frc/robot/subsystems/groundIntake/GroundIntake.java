package frc.robot.subsystems.groundIntake;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.motors.MotorFlex;
import frc.robot.util.SubsystemDM;

public class GroundIntake extends SubsystemDM {

  DigitalInput limitSwitch = new DigitalInput(2);

  MotorFlex tiltMotor =
      new MotorFlex(getName(), GroundIntakeConstants.TILT_MOTOR_CANID, -1, null, true);
  MotorFlex driveMotor =
      new MotorFlex(getName(), GroundIntakeConstants.DRIVE_MOTOR_CANID, -2, null, true);

  public GroundIntake() {
    tiltMotor.setMaxMotionPositionParameters(20, 20, 0.1);
    tiltMotor.setBrakeMode(true);
    driveMotor.setBrakeMode(true);
  }

  public double tiltTargetPosition = 0.0;

  public enum State {
    HOMING,
    RETRACTING,
    EXTENDING,
    IDLE,
    CLIMB_ADJUST
  }

  // Basic Motor Methods
  public void intake() {
    driveMotor.setSpeed(GroundIntakeConstants.INTAKE_POWER);
  }

  public void eject() {
    driveMotor.setSpeed(GroundIntakeConstants.EJECT_POWER);
  }

  public void stopIntake() {
    driveMotor.setSpeed(0);
  }

  public void stopTilt() {
    tiltMotor.setSpeed(0);
  }

  // Limit Switch Methods
  public boolean isForwardLimitSwitchTriggered() {
    return tiltMotor.getForwardLimitSwitch();
  }

  public boolean isReverseLimitSwitchTriggered() {
    return tiltMotor.getReverseLimitSwitch();
  }

  // Methods to check whether intake is retracted/extended
  public boolean isGroundIntakeRetracted() {
    return isReverseLimitSwitchTriggered();
  }

  public boolean isGroundIntakeExtended() {
    return isForwardLimitSwitchTriggered();
  }

  public State state = State.IDLE;

  @Override
  public void periodic() {
    SmartDashboard.putString("GIState", state.toString());
    SmartDashboard.putNumber("GIPosition", tiltMotor.getPos());
    SmartDashboard.putBoolean("GIForward", tiltMotor.getForwardLimitSwitch());
    SmartDashboard.putBoolean("GIBackward", tiltMotor.getReverseLimitSwitch());

    if (state == State.HOMING) {
      if (isReverseLimitSwitchTriggered()) {
        stopTilt();
        System.out.println("Reverse limit switch triggered.");
        tiltMotor.setEncoderPosition(0);
        state = State.IDLE;
        return;
      }

    } else if (state == State.EXTENDING) {
      if (isForwardLimitSwitchTriggered()) {
        stopTilt();
        tiltMotor.setBrakeMode(
            false); // Sets brakemode to false so that intake can fall to the bumper
        System.out.println("Forward limit switch triggered.");
        state = State.IDLE;
        return;
      }

    } else if (state == State.RETRACTING) {
      if (-0.2 <= tiltMotor.getPos() && tiltMotor.getPos() <= 0.2) {
        stopTilt();
        state = State.IDLE;
        return;

      } else if (isReverseLimitSwitchTriggered()) {
        stopTilt();
        System.out.println("Reverse limit switch triggered during retracting.");
        state = State.IDLE;
        return;
      }

    } else if (state == State.CLIMB_ADJUST) {
      if (Math.abs(tiltMotor.getPos() - tiltTargetPosition) <= 0.01) {
        stopTilt();
        state = State.IDLE;
      }
      return;

    } else if (state == State.IDLE) {
      return;
    }
  }

  public void homeGroundIntake() {
    if (!isReverseLimitSwitchTriggered()) {
      tiltMotor.setBrakeMode(true);
      tiltMotor.setSpeed(GroundIntakeConstants.HOME_SPEED);
    }
  }

  public void extendGroundIntake() {
    tiltMotor.setBrakeMode(true);
    tiltMotor.setSpeed(GroundIntakeConstants.EXTEND_SPEED);
  }

  public void retractGroundIntake() {
    if (!isReverseLimitSwitchTriggered()) {
      tiltMotor.setBrakeMode(true);
      tiltMotor.setMagicPosition(0);
    }
  }

  public void adjustGroundIntake(double position) {
    tiltTargetPosition = position;
    tiltMotor.setMagicPosition(position);
  }

  // All ground intake commands
  public Command IntakeCoralCommand() {
    state = State.RETRACTING;
    return startEnd(this::intake, this::stopIntake);
  }

  public Command HomeIntakeCommand() {
    state = State.HOMING;
    return run(() -> homeGroundIntake()).until(() -> state == State.IDLE);
  }

  public Command ExtendIntakeCommand() {
    state = State.EXTENDING;
    return run(() -> extendGroundIntake()).until(() -> state == State.IDLE);
  }

  public Command ejectCoralCommand() {
    return startEnd(this::eject, this::stopIntake).withTimeout(5);
  }

  public Command AdjustForClimbCommand(double inputPosition) {
    state = State.CLIMB_ADJUST;
    return run(() -> adjustGroundIntake(inputPosition)).until(() -> state == State.IDLE);
  }
}
