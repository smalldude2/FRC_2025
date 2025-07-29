package frc.robot.subsystems.endEffector.intake;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.motors.MotorSparkMax;
import frc.robot.util.SubsystemDM;

public class EndEffectorIntake extends SubsystemDM {

  private MotorSparkMax effectorIntakeMotor =
      new MotorSparkMax(
          "coralEffectorMotor",
          EndEffectorIntakeConstants.effectorIntakeMotorCanId,
          -1,
          null,
          false,
          true);

  private State state = State.IDLE;

  // private int settingDuration = 250;
  // private int homingDuration = 250;

  public EndEffectorIntake() {
    effectorIntakeMotor.setBrakeMode(true);
    effectorIntakeMotor.setCurrentLimit(EndEffectorIntakeConstants.max_current);
  }

  public void startIntaking() {
    state = State.INTAKING;
    effectorIntakeMotor.setSpeed(EndEffectorIntakeConstants.intake_speed);
  }

  public void stopMoving() {
    state = State.IDLE;
    effectorIntakeMotor.setSpeed(0);
  }

  public void startReversing() {
    state = State.REVERSE;
    effectorIntakeMotor.setSpeed(EndEffectorIntakeConstants.reverse_speed);
  }

  private enum State {
    INTAKING,
    IDLE,
    REVERSE,
    REVERSED,
  }

  // public void MoveToPosition(double position) {
  //   Log.logf("Reached target position: %.3f\n", position);
  //   settingDuration = 250;
  //   settingDuration--;
  //   if (settingDuration < 0) {
  //     Log.logf("Could not move to position \n");
  //     return;
  //   }
  // }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Eff Current", effectorIntakeMotor.getMotorCurrent());

    if (state == State.INTAKING) {
      if (effectorIntakeMotor.getMotorCurrent() >= EndEffectorIntakeConstants.current_limit) {
        effectorIntakeMotor.setSpeed(EndEffectorIntakeConstants.holding_speed);
        state = State.IDLE;
        return;
      }

    } else if (state == State.REVERSE) {
      return;
    } else if (state == State.REVERSED) {
      return;

      // else if (state == State.Homing) {
      //   if (!limitSwitch.get()) {
      //     Log.logf("hit limit switch\n");
      //     // effectorTiltMotor.setSpeed(0); // Stop the motor
      //     state = State.Homed; // Update state to Homed
      //     // effectorTiltMotor.setPosition(0); // Reset position to 0
      //     return;
      //   }
      //   homingDuration--; // Decrement duration
      //   Log.logf("Time for the homing sequence %d/n", homingDuration);
      //   if (homingDuration < 0) {
      //     Log.logf("Homing sibling elevator failed \n");
      //     state = State.FailedHome; // Update state to FailedHome
      //     // effectorTiltMotor.setSpeed(0); // Stop the motor
      //     return;
      //   }
      // } else if (state == State.Homed) {
      //   // check if homed
      //   if (!limitSwitch.get()) {
      //     // if (effectorTiltMotor.getVelocity() < 0) {
      //     // Log.logf("Homed but moving down \n");
      //     // effectorTiltMotor.setSpeed(0); // Stop the motor
      //     // effectorTiltMotor.setPosition(0); // Reset position to 0
      //     // }
      //   }
      //   return;
      // } else if (state == State.FailedHome) {
      //   return;

    } else if (state == State.IDLE) {
      return;
    }
  }

  public Command IntakeCommand() {
    return run(() -> startIntaking());
  }

  // public Command moveToCommand(double position) {
  //   return run(() -> MoveToPosition(position));
  // }

  public Command stopMovingCommand() {
    return run(() -> stopMoving());
  }

  public Command ReverseCommand() {
    return startEnd(this::startReversing, this::stopMoving).withTimeout(5);
  }
}
