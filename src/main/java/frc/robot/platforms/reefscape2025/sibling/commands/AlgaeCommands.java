package frc.robot.platforms.reefscape2025.sibling.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.endEffector.arm.EndEffectorArm;
import frc.robot.subsystems.endEffector.intake.EndEffectorIntake;
import frc.robot.subsystems.siblingElevator.SiblingElevator;

public class AlgaeCommands {
  private static Command collectAlgae(
      SiblingElevator elevator,
      EndEffectorArm arm,
      EndEffectorIntake intake,
      Drive drive,
      double elevatorHeight) {

    return Commands.sequence(
        // Make sure assemblies are homed
        elevator.MoveToPositionCommand(elevatorHeight), // elevator goes to lvl 3 reef
        (arm.MoveToPositionCommand(280)), // angle of arm to collect algae
        PathfindingCommands.driveToNearestAlgaeL2(drive)); // drive to nearest algae
  }

  public static Command scoreBarge(
      SiblingElevator elevator, EndEffectorArm arm, EndEffectorIntake intake, Drive drive) {

    return Commands.sequence(
        // PathfindingCommands.driveToNearestBarge(drive)
        arm.MoveToPositionCommand(190)
            .alongWith(elevator.MoveToPositionCommand(22)) // move arm to barge position
            .withName("ScoreBarge"));
  }

  public static Command collectAlgaeL2(
      SiblingElevator elevator, EndEffectorArm arm, EndEffectorIntake intake, Drive drive) {
    return collectAlgae(elevator, arm, intake, drive, 8);
  }

  public static Command collectAlgaeL3(
      SiblingElevator elevator, EndEffectorArm arm, EndEffectorIntake intake, Drive drive) {
    return collectAlgae(elevator, arm, intake, drive, 8);
  }
}
