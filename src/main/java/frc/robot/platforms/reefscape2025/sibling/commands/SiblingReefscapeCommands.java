package frc.robot.platforms.reefscape2025.sibling.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.WaitCommand;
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
  public static final double safeClimber = 0.25;

  public static class CommandUtility {

    public static Command isClimberSafe(SiblingClimber climber) {
      return climber.Extend(safeClimber)
          .unless(() -> climber.getAbsoluteEncoderPosition() >= safeClimber)
          .withName("safe climber");
    }

    public static Command isElevatorSafe(SiblingElevator elevator) {
      return elevator.MoveToPositionCommand(safeElevator)
          .unless(() -> elevator.getPositionInInches() >= safeElevator)
          .withName("safe elevator");
    }

    public static Command isArmSafe(EndEffectorArm arm) {
      return arm.MoveToPositionCommand(safeShoulder)
          .unless(
              () ->
                  arm.getEndEffectorAngle() <= safeShoulderUpper
                      && arm.getEndEffectorAngle() >= safeShoulderLower)
          .withName("safe shoulder");
    }

    public static Command isGroundSafe(GroundIntake groundIntake) {
      return groundIntake
          .ExtendIntakeCommand()
          .unless(() -> groundIntake.isGroundIntakeExtended())
          .withName("safe ground");
    }

    public static Command scoreAdjustmentCommand(
        EndEffectorArm arm,
        SiblingElevator elevator,
        SiblingClimber climber,
        GroundIntake groundIntake) {
      return Commands.sequence(
              isGroundSafe(groundIntake),
              (isElevatorSafe(elevator)),
              isArmSafe(arm),
              isClimberSafe(climber))
          .withName("ScoreAdjustment");
    }

    public static Command extendClimber(SiblingClimber climber, double position) {
      return climber.SetUnLock().andThen(new WaitCommand(0.1)).andThen(climber.Extend(position));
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
          .andThen(elevator.MoveToPositionCommand(5))

          // .andThen(arm.ScoreCoralCommand(35)))
          .withName("SibCoralLevelL1");
    }

    public static Command positionCoralL2(
        SiblingElevator elevator,
        EndEffectorArm arm,
        SiblingClimber climber,
        GroundIntake groundIntake) {
      return CommandUtility.scoreAdjustmentCommand(arm, elevator, climber, groundIntake)
          .andThen(elevator.MoveToPositionCommand(7))

          // .andThen(arm.ScoreCoralCommand(35)))
          .withName("SibCoralLevelL2");
    }

    public static Command positionCoralL3(
        SiblingElevator elevator,
        EndEffectorArm arm,
        SiblingClimber climber,
        GroundIntake groundIntake) {
      return CommandUtility.scoreAdjustmentCommand(arm, elevator, climber, groundIntake)
          .andThen(elevator.MoveToPositionCommand(9))

          // .andThen(arm.ScoreCoralCommand(35)))
          .withName("SibCoralLevelL3");
    }

    public static Command positionCoralL4(
        SiblingElevator elevator,
        EndEffectorArm arm,
        SiblingClimber climber,
        GroundIntake groundIntake) {
      return CommandUtility.scoreAdjustmentCommand(arm, elevator, climber, groundIntake)
          .andThen(elevator.MoveToPositionCommand(15))

          // .andThen(arm.ScoreCoralCommand(20)))
          .withName("SibCoralLevelL4");
    }

    public static Command scoreCoralCommandLeft(EndEffectorIntake endEffectorIntake, Drive drive) {
      return PathfindingCommands.driveToNearestCoralLeft(drive).withName("CoralScoreLeft");
    }

    public static Command scoreCoralCommandRight(EndEffectorIntake endEffectorIntake, Drive drive) {
      return PathfindingCommands.driveToNearestCoralRight(drive)
          .andThen(endEffectorIntake.ReverseCommandCoral())
          .withName("CoralScoreRight");
    }

    public static Command intakeAdjustmentCommand(SiblingElevator elevator, EndEffectorArm arm) {
      return elevator.MoveToPositionCommand(8).andThen(arm.MoveToPositionCommand(0));
    }

    public static Command intakeCoral(
        Indexer indexer,
        GroundIntake groundIntake,
        SiblingElevator elevator,
        EndEffectorArm arm,
        EndEffectorIntake endEffector) {

      return Commands.sequence(
              intakeAdjustmentCommand(elevator, arm)
                  .unless(() -> elevator.getPositionInInches() >= 8 && !arm.isNearHome()),
              groundIntake.IntakeCoralCommand().withDeadline(indexer.IndexCommand()),
              endEffector.IntakeCommandCoral().alongWith(elevator.MoveToPositionCommand(0)),
              elevator.MoveToPositionCommand(14))
          .withName("IntakeCoral");
    }

    public static Command ejectCoralCommand(Indexer indexer, GroundIntake groundIntake) {
      return indexer.ejectIndexCommand().alongWith(groundIntake.ejectCoralCommand());
    }

    // public static Command scoreCoralL4(
    //     Drive drive,
    //     SiblingClimber climber,
    //     SiblingElevator elevator,
    //     GroundIntake groundIntake,
    //     EndEffectorArm arm,
    //     EndEffectorIntake effectorIntake,
    //     BooleanSupplier whichSide) { //true is left, false is right

    //       return Commands.sequence(Commands.either(
    //         scoreCoralCommandLeft(effectorIntake, drive),
    //         scoreCoralCommandRight(effectorIntake, drive), whichSide)

    //       )

    // }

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
