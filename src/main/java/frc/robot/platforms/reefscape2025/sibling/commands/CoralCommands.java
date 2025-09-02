package frc.robot.platforms.reefscape2025.sibling.commands;

import java.util.function.BooleanSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.endEffector.arm.EndEffectorArm;
import frc.robot.subsystems.endEffector.intake.EndEffectorIntake;
import frc.robot.subsystems.groundIntake.GroundIntake;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.siblingClimber.SiblingClimber;
import frc.robot.subsystems.siblingElevator.SiblingElevator;

public class CoralCommands {

  private static boolean driveCoralLeft = false; // which side the robot scores coral on

  private static void setLeftOrRight(boolean left) {
    driveCoralLeft = left;
  }

  public static Command rotateShoulder(
      EndEffectorArm arm,
      Double angle,
      GroundIntake groundIntake,
      SiblingClimber climber,
      SiblingElevator elevator) {
    return ConstraintCommands.scoreAdjustmentCommand(arm, elevator, climber, groundIntake)
        .andThen(arm.MoveToPositionCommand(angle));
  }

  public static Command rotateShoulderReverse(
      EndEffectorArm arm,
      Integer angle,
      GroundIntake groundIntake,
      SiblingClimber climber,
      SiblingElevator elevator) {
    return ConstraintCommands.scoreAdjustmentCommand(arm, elevator, climber, groundIntake)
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
    return ConstraintCommands.scoreAdjustmentCommand(arm, elevator, climber, groundIntake)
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
            ConstraintCommands.scoreAdjustmentCommand(arm, elevator, climber, groundIntake),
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
    return ConstraintCommands.scoreAdjustmentCommand(arm, elevator, climber, groundIntake)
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
            ConstraintCommands.intakeAdjustmentCommand(elevator, arm)
                .unless(() -> elevator.getPositionInInches() >= 8 && !arm.isNearHome()),
            groundIntake.IntakeCoralCommand().withDeadline(indexer.IndexCommand()),
            endEffector.IntakeCommandCoral().alongWith(elevator.MoveToPositionCommand(0)),
            elevator.MoveToPositionCommand(8)) // was 14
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
    return PathfindingCommands.driveToNearestL1(drive);
  }

  public static Command driveToCoralL2(Drive drive) {
    return driveCoralLeft
        ? PathfindingCommands.driveToNearestCoralLeftL2(drive)
        : PathfindingCommands.driveToNearestCoralRightL2(drive);
  }
  
  public static Command driveToCoralL3(Drive drive) {
    return driveCoralLeft
        ? PathfindingCommands.driveToNearestCoralRightL3(drive)
        : PathfindingCommands.driveToNearestCoralLeftL3(drive);
  }
  
  public static Command driveToCoralL4(Drive drive) {
    return driveCoralLeft
        ? PathfindingCommands.driveToNearestCoralRightL4(drive)
        : PathfindingCommands.driveToNearestCoralLeftL4(drive);
  }

  public static Command scoreCoralL1(
      Drive drive,
      SiblingElevator elevator,
      EndEffectorArm arm,
      EndEffectorIntake endEffector,
      SiblingClimber climber,
      GroundIntake groundIntake
  ) {
    return Commands.sequence(
      driveToCoralL1(drive)
      .alongWith(ConstraintCommands.scoreAdjustmentCommand(arm, elevator, climber, groundIntake)),
      positionCoralL1(elevator, arm, climber, groundIntake)
    );
  }

  public static Command scoreCoralL3(
      Drive drive,
      SiblingElevator elevator,
      EndEffectorArm arm,
      EndEffectorIntake endEffector,
      SiblingClimber climber,
      GroundIntake groundIntake
      
  ) {
    return Commands.sequence(
      driveToCoralL3(drive)
      .alongWith(ConstraintCommands.scoreAdjustmentCommand(arm, elevator, climber, groundIntake)),
      positionCoralL3(elevator, arm, climber, groundIntake)
    );
  }

  public static Command scoreCoralL4(
      Drive drive,
      SiblingElevator elevator,
      EndEffectorArm arm,
      EndEffectorIntake endEffector,
      SiblingClimber climber,
      GroundIntake groundIntake
  ) {
    return Commands.sequence(
      driveToCoralL4(drive)
      .alongWith(ConstraintCommands.scoreAdjustmentCommand(arm, elevator, climber, groundIntake)),
      positionCoralL4(elevator, arm, climber, groundIntake)
    );
  }
}
