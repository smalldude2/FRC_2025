package frc.robot.platforms.reefscape2025.sibling.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.endEffector.arm.EndEffectorArm;
import frc.robot.subsystems.endEffector.intake.EndEffectorIntake;
import frc.robot.subsystems.groundIntake.GroundIntake;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.siblingClimber.SiblingClimber;
import frc.robot.subsystems.siblingElevator.SiblingElevator;

public class SiblingReefscapeCommands {
  public static final int safeElevator = 8;
  public static final int safeShoulderUpper = 5;
  public static final int safeShoulderLower = -5;
  public static final int safeShoulder = 0;
  public static final int safeClimber = 70;

  public static class CommandUtility {
    public static Command isElevatorSafe(SiblingElevator elevator) {
      return elevator.MoveToPositionCommand(safeElevator)
          .unless(() -> elevator.getPositionInInches() > safeElevator)
          .withName("safe elevator");
    }

    public static Command isArmSafe(EndEffectorArm arm) {
      return arm.MoveToPositionCommand(safeShoulder)
          .unless(
              () ->
                  arm.getEndEffectorAngle() < safeShoulderUpper
                      && arm.getEndEffectorAngle() > safeShoulderLower)
          .withName("safe shoulder");
    }

    public static Command isGroundSafe(GroundIntake groundIntake) {
      return groundIntake
          .ExtendIntakeCommand()
          .unless(() -> groundIntake.isGroundIntakeExtended())
          .withName("safe ground");
    }

    public static Command intakeAdjustmentCommand(SiblingElevator elevator, EndEffectorArm arm) {
      return elevator.MoveToPositionCommand(8).andThen(arm.MoveToPositionCommandReverse(0));
    }

    public static Command scoreAdjustmentCommand(
        EndEffectorArm arm,
        SiblingElevator elevator,
        SiblingClimber climber,
        GroundIntake groundIntake) {
      return Commands.sequence(
              isGroundSafe(groundIntake).alongWith(isElevatorSafe(elevator)), isArmSafe(arm))
          .withName("ScoreAdjustment");
    }
  }

  public static class Coral {
    public static Command rotateShoulder(
        EndEffectorArm arm,
        Double angle,
        GroundIntake groundIntake,
        SiblingClimber climber,
        SiblingElevator elevator) {
      return CommandUtility.scoreAdjustmentCommand(arm, elevator, climber, groundIntake)
          .andThen(arm.MoveToPositionCommand(angle));
    }

    public static Command rotateShoulderReverse(
        EndEffectorArm arm,
        Integer angle,
        GroundIntake groundIntake,
        SiblingClimber climber,
        SiblingElevator elevator) {
      return CommandUtility.scoreAdjustmentCommand(arm, elevator, climber, groundIntake)
          .andThen(arm.MoveToPositionCommandReverse(angle));
    }

    public static Command moveElevator(SiblingElevator elevator, Double height) {
      return elevator.MoveToPositionCommand(height);
    }

    public static Command positionCoralL1(
        SiblingElevator elevator,
        EndEffectorArm arm,
        SiblingClimber climber,
        GroundIntake groundIntake) {
      return CommandUtility.scoreAdjustmentCommand(arm, elevator, climber, groundIntake)
          .andThen(elevator.MoveToPositionCommand(8))
          .andThen(arm.MoveToPositionCommand(310))
          .withName("SibCoralLevelL1");
    }

    // Elevator is 0 inches and arm is 245 degrees
    public static Command positionCoralL3(
        SiblingElevator elevator,
        EndEffectorArm arm,
        SiblingClimber climber,
        GroundIntake groundIntake) {
      return Commands.sequence(
              CommandUtility.scoreAdjustmentCommand(arm, elevator, climber, groundIntake),
              (arm.MoveToPositionCommandReverse(100)),
              // (elevator.MoveToPositionCommand(0)),
              (arm.MoveToPositionCommandReverse(245)))
          .withName("SibCoralLevelL3");
    }

    // L4 = Elevator 15 inches and arm is 225 degrees
    public static Command positionCoralL4(
        SiblingElevator elevator,
        EndEffectorArm arm,
        SiblingClimber climber,
        GroundIntake groundIntake) {
      return CommandUtility.scoreAdjustmentCommand(arm, elevator, climber, groundIntake)
          .andThen(elevator.MoveToPositionCommand(15))
          .andThen(arm.MoveToPositionCommandReverse(225))
          .withName("SibCoralLevelL4");
    }

    public static Command IntakeCoralEndEffector(EndEffectorIntake endEffectorIntake) {
      return endEffectorIntake.IntakeCommandCoral();
    }

    public static Command ScoreCoralCommand(EndEffectorIntake endEffectorIntake) {
      return endEffectorIntake.ReverseCommandCoral();
    }

    public static Command intakeCoral(
        Indexer indexer,
        GroundIntake groundIntake,
        SiblingElevator elevator,
        EndEffectorArm arm,
        EndEffectorIntake endEffector) {

      return Commands.sequence(
              CommandUtility.intakeAdjustmentCommand(elevator, arm)
                  .unless(() -> elevator.getPositionInInches() >= 8 && !arm.isNearHome()),
              groundIntake.IntakeCoralCommand().withDeadline(indexer.IndexCommand()),
              endEffector.IntakeCommandCoral().alongWith(elevator.MoveToPositionCommand(0)),
              elevator.MoveToPositionCommand(8)) // was 14
          .withName("IntakeCoral");
    }

    // Drive commands to test the coral scoring + this is not final
    public static Command driveToCoralL4(Drive drive, boolean goRight) {
      return goRight
          ? PathfindingCommands.driveToNearestCoralRightL4(drive)
          : PathfindingCommands.driveToNearestCoralLeftL4(drive);
    }

    public static Command driveToCoralL3(Drive drive, boolean goRight) {
      return goRight
          ? PathfindingCommands.driveToNearestCoralRightL3(drive)
          : PathfindingCommands.driveToNearestCoralLeftL3(drive);
    }

    public static Command drivetoCoralL1(Drive drive) {
      return PathfindingCommands.driveToNearestL1(drive);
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

    public static Command collectAlgaeL2(
        SiblingElevator elevator, EndEffectorArm arm, EndEffectorIntake intake, Drive drive) {
      return Algae.collectAlgae(elevator, arm, intake, drive, 6);
    }

    public static Command collectAlgaeL3(
        SiblingElevator elevator, EndEffectorArm arm, EndEffectorIntake intake, Drive drive) {
      return Algae.collectAlgae(elevator, arm, intake, drive, 8);
    }
  }

  public static class ReefscapeDriveCommands {
    // Drive commands to test the coral scoring + this is not final
    public static Command driveToCoralL4(Drive drive, boolean goRight) {
      return goRight
          ? PathfindingCommands.driveToNearestCoralRightL4(drive)
          : PathfindingCommands.driveToNearestCoralLeftL4(drive);
    }

    public static Command driveToCoralL3(Drive drive, boolean goRight) {
      return goRight
          ? PathfindingCommands.driveToNearestCoralRightL3(drive)
          : PathfindingCommands.driveToNearestCoralLeftL3(drive);
    }

    public static Command drivetoCoralL1(Drive drive) {
      return PathfindingCommands.driveToNearestAlgae(drive);
    }
  }
}
