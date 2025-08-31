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

    // TODO: Maybe make it so that if either the lvl 2 or 3 algae collection fails
    // it runs again?

    return Commands.sequence(
        // Make sure assemblies are homed
        arm.MoveToPositionCommand(0.0)
            .andThen(elevator.MoveToPositionCommand(0.0))
            .onlyIf(() -> !elevator.isNearHome() || !arm.isNearHome()),
        PathfindingCommands.driveToStartOf(drive, PathfindingCommands.BLUE_ALGAE_POSES_L3)
            .alongWith(
                elevator.MoveToPositionCommand(elevatorHeight) // elevator goes to lvl 3 reef
                    .andThen(arm.MoveToPositionCommand(90))), // angle of arm to collect algae
        PathfindingCommands.driveToEndOf(drive, PathfindingCommands.BLUE_ALGAE_POSES_L3),
        intake.IntakeAlgaeCommand(), // intake algae
        arm.MoveToPositionCommand(225) // rotate arm over ground intake to hold algae
            .alongWith(elevator.MoveToPositionCommand(0.0))); // zeros elevator
  }

  public static Command scoreBarge(
      SiblingElevator elevator, EndEffectorArm arm, EndEffectorIntake intake, Drive drive) {

    return Commands.sequence(
            PathfindingCommands.driveToNearestBarge(drive)
                .alongWith(
                    elevator.MoveToPositionCommand(15).andThen(arm.MoveToPositionCommand(30))),
            intake.ReverseCommandAlgae())
        .withName("ScoreBarge");
  }

  public static Command collectAlgaeL2(
      SiblingElevator elevator, EndEffectorArm arm, EndEffectorIntake intake, Drive drive) {
    return collectAlgae(elevator, arm, intake, drive, 6);
  }

  public static Command collectAlgaeL3(
      SiblingElevator elevator, EndEffectorArm arm, EndEffectorIntake intake, Drive drive) {
    return collectAlgae(elevator, arm, intake, drive, 8);
  }

  // Drive commands for algae pickup and barge scoring
  public static Command driveToNearestAlgaeL2(Drive drive) {
    return PathfindingCommands.driveToNearestAlgaeL2(drive);
  }

  public static Command driveToNearestAlgaeL3(Drive drive) {
    return PathfindingCommands.driveToNearestAlgaeL3(drive);
  }

  public static Command driveToNearestBarge(Drive drive) {
    return PathfindingCommands.driveToNearestBarge(drive);
  }
}
