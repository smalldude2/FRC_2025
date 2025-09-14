package frc.robot.platforms.reefscape2025.sibling.commands;

import static frc.robot.util.Log.logf;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ConditionalCommand;
import edu.wpi.first.wpilibj2.command.PrintCommand;
import frc.robot.platforms.PlatformBase;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.endEffector.arm.EndEffectorArm;
import frc.robot.subsystems.endEffector.intake.EndEffectorIntake;
import frc.robot.subsystems.groundIntake.GroundIntake;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.siblingClimber.SiblingClimber;
import frc.robot.subsystems.siblingElevator.SiblingElevator;

public class CoralCommands {

  private static void setLeftOrRight(boolean value) {
    PlatformBase.driveCoralLeft = value;
    logf("Set drive Coral %b", value);
  }

  // public static Command rotateShoulder(
  // EndEffectorArm arm,
  // Double angle,
  // GroundIntake groundIntake,
  // SiblingClimber climber,
  // SiblingElevator elevator) {
  // return ConstraintCommands.scoreAdjustmentCommand(arm, elevator, climber,
  // groundIntake)
  // .andThen(arm.MoveToPositionCommand(angle));
  // }

  // public static Command rotateShoulderReverse(
  // EndEffectorArm arm,
  // Integer angle,
  // GroundIntake groundIntake,
  // SiblingClimber climber,
  // SiblingElevator elevator) {
  // return ConstraintCommands.scoreAdjustmentCommand(arm, elevator, climber,
  // groundIntake)
  // .andThen(arm.MoveToPositionCommandReverse(angle));
  // }

  public static Command moveElevator(SiblingElevator elevator, Double height) {
    return elevator.MoveToPositionCommand(height);
  }

  public static Command positionCoralL1(
      SiblingElevator elevator,
      EndEffectorArm arm,
      SiblingClimber climber,
      GroundIntake groundIntake) {
    return elevator.MoveToPositionCommand(8)
        .andThen(arm.MoveToPositionCommand(310))
        .withName("SibCoralLevelL1");
  }

  // L4 = Elevator 15 inches and arm is 225 degrees
  public static Command positionCoralL2(
      SiblingElevator elevator,
      EndEffectorArm arm,
      SiblingClimber climber,
      GroundIntake groundIntake) {
    return arm.MoveToPositionCommand(265)
        .andThen(elevator.MoveToPositionCommand(0))
        .withName("SibCoralLevelL2");
  }
  ;

  // Elevator is 0 inches and arm is 245 degrees
  public static Command positionCoralL3(
      SiblingElevator elevator,
      EndEffectorArm arm,
      SiblingClimber climber,
      GroundIntake groundIntake) {
    return arm.MoveToPositionCommandReverse(100)
        .andThen(
            Commands.waitUntil(() -> arm.nearTarget()).andThen(elevator.MoveToPositionCommand(0)))
        .andThen(arm.MoveToPositionCommandReverse(245))
        .withName("SibCoralLevelL3");
  }

  // L4 = Elevator 15 inches and arm is 225 degrees
  public static Command positionCoralL4(
      SiblingElevator elevator,
      EndEffectorArm arm,
      SiblingClimber climber,
      GroundIntake groundIntake) {
    return new PrintCommand("*********************SOMETHING IMPORTANT *****************")
        .alongWith(
            elevator.MoveToPositionCommand(14)
                .andThen(arm.MoveToPositionCommandReverse(225))
                .withName("SibCoralLevelL4"));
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
            ConstraintCommands.intakeAdjustmentCommand(elevator, arm)
                .unless(() -> elevator.getPositionInInches() >= 8 && !arm.isNearHome()),
            groundIntake.IntakeCoralCommand().withDeadline(indexer.IndexCommand()),
            endEffector.IntakeCommandCoral().alongWith(elevator.MoveToPositionCommand(0)),
            elevator.MoveToPositionCommand(8)) // was 14
        .withName("IntakeCoral");
  }

  public static Command ejectIntake(Indexer indexer, GroundIntake groundIntake) {

    return groundIntake
        .ejectCoralCommand()
        .alongWith(indexer.ejectIndexCommand())
        .withName("IntakeCoral");
  }

  public static Command setCoralLeft() {
    return Commands.runOnce(() -> setLeftOrRight(true));
  }

  public static Command setCoralRight() {
    return Commands.runOnce(() -> setLeftOrRight(false));
  }

  // Drive commands to test the coralscoring
  public static Command driveToCoralL1(Drive drive) {
    return PathfindingCommands.driveToStartOf(drive, PathfindingCommands.BLUE_CORAL_POSES_L1)
        .andThen(
            PathfindingCommands.lineupToNearest(drive, PathfindingCommands.BLUE_CORAL_POSES_L1));
  }

  public static Command driveToCoralL2(Drive drive) {
    return new ConditionalCommand(
        PathfindingCommands.driveToStartOf(drive, PathfindingCommands.BLUE_CORAL_POSES_LEFT_L2)
            .andThen(
                PathfindingCommands.lineupToNearest(
                    drive, PathfindingCommands.BLUE_CORAL_POSES_LEFT_L2)),
        PathfindingCommands.driveToStartOf(drive, PathfindingCommands.BLUE_CORAL_POSES_RIGHT_L2)
            .andThen(
                PathfindingCommands.lineupToNearest(
                    drive, PathfindingCommands.BLUE_CORAL_POSES_RIGHT_L2)),
        () -> PlatformBase.driveCoralLeft);
  }

  public static Command driveToCoralL3(Drive drive) {
    return new ConditionalCommand(
        PathfindingCommands.driveToStartOf(drive, PathfindingCommands.BLUE_CORAL_POSES_LEFT_L3)
            .andThen(
                PathfindingCommands.lineupToNearest(
                    drive, PathfindingCommands.BLUE_CORAL_POSES_LEFT_L3)),
        PathfindingCommands.driveToStartOf(drive, PathfindingCommands.BLUE_CORAL_POSES_RIGHT_L3)
            .andThen(
                PathfindingCommands.lineupToNearest(
                    drive, PathfindingCommands.BLUE_CORAL_POSES_RIGHT_L3)),
        () -> PlatformBase.driveCoralLeft);
  }

  public static Command driveToCoralL4(Drive drive) {
    return new ConditionalCommand(
        PathfindingCommands.driveToStartOf(drive, PathfindingCommands.BLUE_CORAL_POSES_LEFT_L4)
            .andThen(
                PathfindingCommands.lineupToNearest(
                    drive, PathfindingCommands.BLUE_CORAL_POSES_LEFT_L4)),
        PathfindingCommands.driveToStartOf(drive, PathfindingCommands.BLUE_CORAL_POSES_RIGHT_L4)
            .andThen(
                PathfindingCommands.lineupToNearest(
                    drive, PathfindingCommands.BLUE_CORAL_POSES_RIGHT_L4)),
        () -> PlatformBase.driveCoralLeft);
  }

  public static Command scoreCoralL1(
      Drive drive,
      SiblingElevator elevator,
      EndEffectorArm arm,
      EndEffectorIntake endEffector,
      SiblingClimber climber,
      GroundIntake groundIntake) {
    return Commands.sequence(
        driveToCoralL1(drive)
            .alongWith(
                ConstraintCommands.scoreAdjustmentCommand(arm, elevator, climber, groundIntake)),
        positionCoralL1(elevator, arm, climber, groundIntake));
  }

  public static Command scoreCoralL2(
      Drive drive,
      SiblingElevator elevator,
      EndEffectorArm arm,
      EndEffectorIntake endEffector,
      SiblingClimber climber,
      GroundIntake groundIntake) {
    return Commands.sequence(
        driveToCoralL2(drive)
            .alongWith(
                ConstraintCommands.scoreAdjustmentCommand(arm, elevator, climber, groundIntake)
                    .andThen(positionCoralL2(elevator, arm, climber, groundIntake))));
  }

  public static Command scoreCoralL3(
      Drive drive,
      SiblingElevator elevator,
      EndEffectorArm arm,
      EndEffectorIntake endEffector,
      SiblingClimber climber,
      GroundIntake groundIntake) {

    return Commands.sequence(
        driveToCoralL3(drive)
            .alongWith(
                ConstraintCommands.scoreAdjustmentCommand(arm, elevator, climber, groundIntake)),
        positionCoralL3(elevator, arm, climber, groundIntake));
  }

  public static Command scoreCoralL4(
      Drive drive,
      SiblingElevator elevator,
      EndEffectorArm arm,
      EndEffectorIntake endEffector,
      SiblingClimber climber,
      GroundIntake groundIntake) {
    return Commands.sequence(
        driveToCoralL4(drive)
            .alongWith(
                ConstraintCommands.scoreAdjustmentCommand(arm, elevator, climber, groundIntake)),
        positionCoralL4(elevator, arm, climber, groundIntake));
  }
}
