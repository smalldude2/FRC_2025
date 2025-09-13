package frc.robot.platforms.reefscape2025.sibling.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.endEffector.arm.EndEffectorArm;
import frc.robot.subsystems.endEffector.intake.EndEffectorIntake;
import frc.robot.subsystems.groundIntake.GroundIntake;
import frc.robot.subsystems.siblingClimber.SiblingClimber;
import frc.robot.subsystems.siblingElevator.SiblingElevator;

public class AlgaeCommands {
  public static Command collectAlgae(
      SiblingElevator elevator,
      EndEffectorArm arm,
      EndEffectorIntake intake,
      Drive drive,
      SiblingClimber climber,
      GroundIntake groundIntake,
      double angle,
      double elevatorHeight) {

    return Commands.sequence(
        // Make sure assemblies are homed
        ConstraintCommands.scoreAdjustmentCommand(arm, elevator, climber, groundIntake),
        elevator.MoveToPositionCommand(elevatorHeight), // elevator goes to lvl 3 reef
        (arm.MoveToPositionCommand(angle)), // angle of arm to collect algae
        intake.IntakeAlgaeCommand()
            .alongWith(
                PathfindingCommands.driveToStartOf(drive, PathfindingCommands.BLUE_ALGAE_POSES_L2)
                    .andThen(
                        PathfindingCommands.lineupToNearest(
                            drive,
                            PathfindingCommands.BLUE_ALGAE_POSES_L2)))); // drive to nearest algae
  }

  public static Command scoreBarge(
      SiblingElevator elevator,
      EndEffectorArm arm,
      EndEffectorIntake intake,
      Drive drive,
      SiblingClimber climber,
      GroundIntake groundIntake) {

    return Commands.sequence(
        // PathfindingCommands.driveToNearestBarge(drive)
        ConstraintCommands.scoreAdjustmentCommand(arm, elevator, climber, groundIntake),
        arm.MoveToPositionCommand(190)
            .alongWith(elevator.MoveToPositionCommand(22)) // move arm to barge position
            .withName("ScoreBarge"));
  }
}
