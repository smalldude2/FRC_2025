package frc.robot.subsystems.siblingElevator;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.motors.MotorKraken;
import frc.robot.util.Log;
import frc.robot.util.SubsystemDM;

public class SiblingElevator extends SubsystemDM {
  private MotorKraken elevatorMotor = new MotorKraken("elevatorMotor", 30, -1, true);
  // Initializes a DigitalInput on DIO 0
  DigitalInput limitSwitch = new DigitalInput(0);

  private enum State {
    Homing,
    Homed,
    FailedHome,
    Reverse,
    MoveToPosition,
    FailPosition,
    Idle
  }

  private State state = State.Idle; // Initial state is Idle
  private int homingDuration = 250; // Duration for homing in 20ms increments
  private int settingDuration = 250;

  public SiblingElevator() {
    elevatorMotor.setBrakeMode(true); // Set brake mode for the motor
  }

  public void BeginHome() {
    if (!limitSwitch.get()) {
      state = State.Homed;
      Log.logf("already homed \n");
      elevatorMotor.setPosition(0); // Reset position to 0
      return; // Already homed, no action needed
    } else {
      elevatorMotor.setSpeed(-0.3);
      state = State.Homing; // Set state to Homing
      Log.logf("start homing \n");
      homingDuration = 250; // Reset homing duration to 250 (5 seconds at 20ms intervals)
      return;
    }
  }

  public void MoveToPosition(double position) {
    elevatorMotor.setPos(position);
    if (elevatorMotor.getPosition() == position) {
      state = State.Idle; // Update state to Idle when the position is reached
      Log.logf("Reached target position: %.3f\n", position);
      settingDuration = 250; // Reset setting duration to 250 (5 seconds at 20ms intervals)
    }
    settingDuration--; // Decrement duration
    if (settingDuration < 0) {
      Log.logf("Could not move to position \n");
      state = State.FailPosition; // Update state to FailedHome
      elevatorMotor.setSpeed(0); // Stop the motor
      return;
    }
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Elv Pos", elevatorMotor.getPosition());
    SmartDashboard.putString("Elv State", state.toString());
    // This method will be called once per scheduler run
    // Implement periodic logic here, such as checking sensors or updating state
    if (state == State.Homing) {
      // make it home
      // check if its homed

      if (!limitSwitch.get()) {
        Log.logf("hit limit switch\n");
        elevatorMotor.setSpeed(0); // Stop the motor
        state = State.Homed; // Update state to Homed
        elevatorMotor.setPosition(0); // Reset position to 0
        return;
      }
      homingDuration--; // Decrement duration
      Log.logf("Time for the homing sequence %d/n", homingDuration);
      if (homingDuration < 0) {
        Log.logf("Homing sibling elevator failed \n");
        state = State.FailedHome; // Update state to FailedHome
        elevatorMotor.setSpeed(0); // Stop the motor
        return;
      }
    } else if (state == State.Homed) {
      // check if homed

      return;
    } else if (state == State.FailedHome) {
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
      Log.logf(" homing reverse \n");
      elevatorMotor.setSpeed(0.1);
      if (!limitSwitch.get()) {
        state = State.Homed; // Update state to Homed
        elevatorMotor.setPosition(0); // Reset position to 0
      }
    } else if (state == State.Idle) {
      return;
    }
  }

  public Command homingCommand() {
    return run(() -> BeginHome());
  }

  public Command moveToPosition(double position) {
    return run(() -> MoveToPosition(position));
  }
}

// I wrote some "pseudo code" for homing.. <@1117937192350793819>  your task is to covert it to java
// and add it to a subsystem for the elevator. Please comment.

// // Called when robot starts or when the user requests manual homing
// Function homing
//    if Elevator is Homed then
//       state = HOMED
//       return
//   // Not homed lower elevator
//   set Elevator Motor Down
//   state = HOMING
//   // Set a variable to limit the time homing is active 250 * 20 ms is 5 seconds.
//   homingDuration = 250
//   return

// Function perioidicHoming  // Called every 20 Milliseconds
//    if state is HOMED or HOMING_FALED then
//      return
//    if state is HOMING then
//       if Elevator is Homed then
//       state = HOMNED
//       set Elevator Motor off
//       return
//     homingDuration--  // Decrement duration
//     if homingDuration < 0 then
//       Alert  Homing Failed
//       state = HOMING_FAILED
//       set Elevator Motor off
//     return
// public Command homingCommand(SiblingElevator elevator) {
//     elevator.BeginHome();
//     return;
// }
