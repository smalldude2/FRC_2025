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
    FailedHome,
    Reverse,
    MoveToPosition,
    FailPosition,
    Idle
  }

  private State state = State.Idle; // Initial state is Homing
  private int homingDuration = 250; // Duration for homing in 20ms increments
  private int settingDuration = 250;
  private double revToInch = 4.258; // each revolution is not 4.3875

  public boolean isHomed = false;
  public boolean isRaised = false;

  public double inches;

  public SiblingElevator() {
    elevatorMotor.setBrakeMode(true); // Set brake mode for the motor
  }

  public void moveToInches(double inches) {
    double position = 15 * (inches / revToInch);
    elevatorMotor.setPositionMotionMagic(position);
  }

  public double getPositionInInches() {
    double position = elevatorMotor.getPosition() * this.revToInch / 15;
    Log.logf("Elevator position in inches: %.3f\n", position);
    return position;
  }

  public double getElevatorHeight() {
    inches = (elevatorMotor.getPosition() * revToInch) / 15;
    return inches;
  }

  public void BeginHome() {
    if (!limitSwitch.get()) {
      state = State.Homed;
      Log.logf("already homed \n");
      elevatorMotor.setPosition(0);
      return;

    } else {
      elevatorMotor.setSpeed(SiblingElevatorConstants.HomingSpeed);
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
    if (state != State.Homed) {
      return;
    }
    moveToInches(position);
    if (Math.abs(elevatorMotor.getPosition()) >= position) {
      Log.logf("Reached target position: %.3f\n", position);
      settingDuration = 250;
      isRaised = true;
      isHomed = false;
    }
    settingDuration--;
    if (settingDuration < 0) {
      Log.logf("Could not move to position \n");
      // state = State.FailPosition;  Update state to FailedHome
      // elevatorMotor.setSpeed(0);  Stop the motor
      return;
    }
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Elv Inch", elevatorMotor.getPosition() * this.revToInch / 15);
    SmartDashboard.putString("Elv State", state.toString());
    SmartDashboard.putBoolean("Lim switch", limitSwitch.get()); // if it is false it is hit
    SmartDashboard.putNumber("Elv Velocity", elevatorMotor.getVelocity());
    // This method will be called once per scheduler run

    if (state == State.Homing) {
      isHomed = false;
      homingDuration--;
      Log.logf("Time for the homing sequence %d/n", homingDuration);

      if (!limitSwitch.get()) {
        Log.logf("hit limit switch\n");
        elevatorMotor.setSpeed(0);
        state = State.Homed;
        elevatorMotor.setPosition(0);

      } else if (homingDuration < 0) {
        Log.logf("Homing sibling elevator failed \n");
        state = State.FailedHome; // Update state to FailedHome
        elevatorMotor.setSpeed(0); // Stop the motor
        return;
      }

    } else if (state == State.Homed) {
      // check if homed
      if (!limitSwitch.get()) {
        isHomed = true;
        isRaised = false;
        if (elevatorMotor.getVelocity() < 0) {
          Log.logf("Homed but moving down \n");
          elevatorMotor.setSpeed(0); // Stop the motor
          elevatorMotor.setPosition(0); // Reset position to 0
        }
      }
      return;

    } else if (state == State.FailedHome) {
      isHomed = false;
      isRaised = true;
      // make it failed home
      // check if its homed
      // if its homed
      return;

    } else if (state == State.FailPosition) {
      // make it failed home
      // check if its homed
      // if its homed
      return;

    } else if (state == State.Reverse) {
      // make it reverse
      // check if its homed
      // if its homed
      isHomed = false;
      Log.logf(" homing reverse \n");
      elevatorMotor.setSpeed(SiblingElevatorConstants.ReverseSpeed);

      if (!limitSwitch.get()) {
        state = State.Homed; // Update state to Homed
        elevatorMotor.setPosition(0); // Reset position to 0
      }

    } else if (state == State.Idle) {
      return;
    }
  }

  public Command HomingCommand() {
    return run(() -> BeginHome()).until(() -> state == State.Idle || state == State.Homed);
  }

  public Command MoveToPositionCommand(double position) {
    // TODO: check the state instead of the distance
    return run(() -> MoveToPosition(position))
        .until(() -> Math.abs(getPositionInInches() - position) < 0.5);
  }
}

// 1 revolution = 4.5 inches
