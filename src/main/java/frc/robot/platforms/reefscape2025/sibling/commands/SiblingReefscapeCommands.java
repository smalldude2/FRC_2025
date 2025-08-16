package frc.robot.platforms.reefscape2025.sibling.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.endEffector.arm.EndEffectorArm;
import frc.robot.subsystems.endEffector.intake.EndEffectorIntake;
import frc.robot.subsystems.groundIntake.GroundIntake;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.siblingElevator.SiblingElevator;

public class SiblingReefscapeCommands {
  public static class Coral {

    public static Command rotateShoulder(EndEffectorArm arm, Integer angle) {
      return arm.MoveToPositionCommand(angle);
    }

    public static Command moveElevator(SiblingElevator elevator, Double height) {
      return elevator.MoveToPositionCommand(height);
    }

    public static Command scoreCoral(SiblingElevator elevator, EndEffectorArm arm) {
      // TODO:
      return arm.MoveToPositionCommand(0.0) // Start homing the end effector
          .andThen(elevator.HomingCommand())
          .withName("CoralLevel"); // TODO test how many seconds the wait command needs to be before
      // homing elv
    }

    public static Command positionCoralL1(SiblingElevator elevator, EndEffectorArm arm) {
      return elevator.MoveToPositionCommand(5)

          // .andThen(arm.ScoreCoralCommand(35)))
          .withName("SibCoralLevelL1");
    }

    public static Command positionCoralL2(SiblingElevator elevator, EndEffectorArm arm) {
      return elevator.MoveToPositionCommand(7)

          // .andThen(arm.ScoreCoralCommand(35)))
          .withName("SibCoralLevelL2");
    }

    public static Command positionCoralL3(SiblingElevator elevator, EndEffectorArm arm) {
      return elevator.MoveToPositionCommand(9)

          // .andThen(arm.ScoreCoralCommand(35)))
          .withName("SibCoralLevelL3");
    }

    public static Command positionCoralL4(SiblingElevator elevator, EndEffectorArm arm) {
      return elevator.MoveToPositionCommand(9)

          // .andThen(arm.ScoreCoralCommand(20)))
          .withName("SibCoralLevelL4");
    }

    public static Command scoreCoralCommandLeft(EndEffectorIntake endEffectorIntake, Drive drive) {
      return PathfindingCommands.driveToNearestCoralLeft(drive)
          .andThen(endEffectorIntake.ReverseCommandCoral())
          .withName("CoralScoreLeft");
    }

    public static Command scoreCoralCommandRight(EndEffectorIntake endEffectorIntake, Drive drive) {
      return PathfindingCommands.driveToNearestCoralRight(drive)
          .andThen(endEffectorIntake.ReverseCommandCoral())
          .withName("CoralScoreRight");
    }

    public static Command adjustmentCommand(SiblingElevator elevator, EndEffectorArm arm) {
      return elevator.MoveToPositionCommand(8).andThen(arm.MoveToPositionCommand(0));
    }

    public static Command intakeCoral(
        Indexer indexer,
        GroundIntake groundIntake,
        SiblingElevator elevator,
        EndEffectorArm arm,
        EndEffectorIntake endEffector) {

      return Commands.sequence(
              adjustmentCommand(elevator, arm)
                  .unless(() -> elevator.getPositionInInches() >= 8 && !arm.isNearHome()),
              groundIntake.IntakeCoralCommand().withDeadline(indexer.IndexCommand()),
              endEffector.IntakeCommandCoral().alongWith(elevator.MoveToPositionCommand(0)),
              elevator.MoveToPositionCommand(14))
          .withName("IntakeCoral");
    }
  }

  public static class Algae {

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
          PathfindingCommands.driveToStartOf(drive, PathfindingCommands.BLUE_ALGAE_POSES)
              .alongWith(
                  elevator.MoveToPositionCommand(elevatorHeight) // elevator goes to lvl 3 reef
                      .andThen(arm.MoveToPositionCommand(90))), // angle of arm to collect algae
          PathfindingCommands.driveToEndOf(drive, PathfindingCommands.BLUE_ALGAE_POSES),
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
  }

  public static Command collectAlgaeL2(
      SiblingElevator elevator, EndEffectorArm arm, EndEffectorIntake intake, Drive drive) {
    return Algae.collectAlgae(elevator, arm, intake, drive, 6);
  }

  public static Command collectAlgaeL3(
      SiblingElevator elevator, EndEffectorArm arm, EndEffectorIntake intake, Drive drive) {
    return Algae.collectAlgae(elevator, arm, intake, drive, 8);
  }
}
