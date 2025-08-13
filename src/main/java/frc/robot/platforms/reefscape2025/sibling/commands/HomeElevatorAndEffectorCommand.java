package frc.robot.platforms.reefscape2025.sibling.commands;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.subsystems.endEffector.arm.EndEffectorArm;
import frc.robot.subsystems.siblingElevator.SiblingElevator;

public class HomeElevatorAndEffectorCommand extends Command {
  private final SiblingElevator elevator;
  private final EndEffectorArm arm;
  private Command homingSequence;
  private boolean finished = false;

  public HomeElevatorAndEffectorCommand(SiblingElevator elevator, EndEffectorArm arm) {
    this.elevator = elevator;
    this.arm = arm;
    addRequirements(elevator, arm);
  }

  // This command will home the elevator and end effector sequentially
  // First, it will home the end effector immediately, then wait 20 seconds before
  // homing the
  // elevator
  // This allows the end effector to be ready before the elevator starts homing
  @Override
  public void initialize() {
    finished = false;
    // Create the homing sequence: start end effector homing immediately,
    // then wait 20 seconds before starting elevator homing
    homingSequence =
        arm.MarkHomeEndEffectorCommand() // Start homing the end effector
            .alongWith(
                new WaitCommand(20)
                    .andThen(elevator.HomingCommand())); // Can add .withTimeout(20) if needed
    // Schedule the homing sequence
    homingSequence.schedule(); // Schedule the sequence to run
  } // If this works, edit your homing commands to use startEnd format

  @Override
  public void execute() {
    // Update SmartDashboard with the status of the homing sequence
    SmartDashboard.putString(
        "HomeCommandStatus", homingSequence.isScheduled() ? "Running" : "Completed");
  }

  @Override
  public void end(boolean interrupted) {
    if (interrupted && homingSequence != null) {
      homingSequence.cancel(); // Cancel the sequence if interrupted
    }
    SmartDashboard.putString("HomeCommandStatus", interrupted ? "Interrupted" : "Finished");
    finished = true;
  }

  @Override
  public boolean isFinished() {
    // The command is finished when the homing sequence completes
    return homingSequence != null && !homingSequence.isScheduled();
  }
}
