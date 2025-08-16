package frc.robot.subsystems.siblingElevator;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.motors.MotorKraken;
import frc.robot.util.Log;
import frc.robot.util.SubsystemDM;

public class SiblingElevator extends SubsystemDM {
  private MotorKraken elevatorMotor =
      new MotorKraken("elevatorMotor", SiblingElevatorConstants.elevatorMotorCanId, -1, true);

  DigitalInput limitSwitch = new DigitalInput(SiblingElevatorConstants.limitSwitchPort);

  private enum State {
    Homing,
    Homed,
    Moving,
    Idle
  }

  private State state = State.Idle; // Initial state is Homing
  private int homingDuration = 250; // Duration for homing in 20ms increments
  private int settingDuration = 250;

  public double inches;

  public SiblingElevator() {
    // elevatorMotor.setBrakeMode(true); TODO: doesnt work // Set brake mode for the
    // motor
    elevatorMotor.setMotorPID(
        SiblingElevatorConstants.tiltP,
        SiblingElevatorConstants.tiltI,
        SiblingElevatorConstants.tiltD,
        SiblingElevatorConstants.tiltV);
  }

  public boolean isNearHome() {
    // Check if the elevator motor is near the home position
    return !limitSwitch.get();
  }

  public void moveToInches(double inches) {
    double position = 15 * (inches / SiblingElevatorConstants.revToInch);
    elevatorMotor.setPositionMotionMagic(position);
  }

  public double getPositionInInches() {
    double position = elevatorMotor.getPosition() * SiblingElevatorConstants.revToInch / 15;
    Log.logf("Elevator position in inches: %.3f\n", position);
    return position;
  }

  public double getElevatorHeight() {
    inches = (elevatorMotor.getPosition() * SiblingElevatorConstants.revToInch) / 15;
    return inches;
  }

  public void BeginHome() {
    if (!limitSwitch.get()) {
      state = State.Homed;
      Log.logf("already homed \n");
      elevatorMotor.setEncoderPosition(0);
      return;

    } else {
      // elevatorMotor.setSpeed(SiblingElevatorConstants.HomingSpeed);
      elevatorMotor.setPositionMotionMagic(0);
      state = State.Homing;
      Log.logf("start homing \n");
      homingDuration = 250;
      return;
    }
  }

  public void StopMoving() {
    elevatorMotor.setSpeed(0); // Stop the elevator motor
    state = State.Idle; // Set state to Idle
    Log.logf("Elevator stopped moving \n");
  }

  public void MoveToPosition(double position) {
    moveToInches(position);
    if (Math.abs(elevatorMotor.getPosition()) >= position) {
      Log.logf("Reached target position: %.3f\n", position);
      settingDuration = 250;
    }
    settingDuration--;
    if (settingDuration < 0) {
      Log.logf("Could not move to position \n");

      return;
    }
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber(
        "Elv Inch", elevatorMotor.getPosition() * SiblingElevatorConstants.revToInch / 15);
    SmartDashboard.putString("Elv State", state.toString());
    SmartDashboard.putBoolean("Lim switch", limitSwitch.get()); // if it is false it is hit
    SmartDashboard.putNumber("Elv Velocity", elevatorMotor.getVelocity());
    // This method will be called once per scheduler run

    if (state == State.Homing) {
      homingDuration--;
      Log.logf("Time for the homing sequence %d/n", homingDuration);

      if (!limitSwitch.get()) {
        Log.logf("hit limit switch\n");
        elevatorMotor.setSpeed(0);
        state = State.Homed;
        elevatorMotor.setEncoderPosition(0);

      } else if (homingDuration < 0) {
        Log.logf("Homing sibling elevator failed \n");
        return;
      }

    } else if (state == State.Homed) {
      // check if homed
      state = State.Idle;
      return;
    } else if (state == State.Moving) {

    } else if (state == State.Idle) {
      return;
    }
  }

  public Command HomingCommand() {
    return run(() -> BeginHome()).until(() -> state == State.Idle || state == State.Homed);
  }

  public Command MoveToPositionCommand(double position) {
    return run(() -> MoveToPosition(position))
        .until(() -> Math.abs(getPositionInInches() - position) < 0.5);
  }
}

// 1 revolution = 4.5 inches
