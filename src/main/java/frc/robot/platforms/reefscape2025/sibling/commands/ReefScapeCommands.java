package frc.robot.platforms.reefscape2025.sibling.commands;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.platforms.reefscape2025.sibling.commands.hold_pose.HoldLastPathPlannerPoseCommand;
import frc.robot.subsystems.climber.Climber;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorConstants;
import frc.robot.subsystems.intake.algae.AlgaeIntake;
import frc.robot.subsystems.intake.coral.CoralIntake;
import frc.robot.subsystems.intake.end_effector.EndEffector;
import frc.robot.subsystems.intake.end_effector.EndEffectorConstants;

public class ReefScapeCommands {
  public static class Coral {
    public static Command scoreCoral(
        Distance elevatorPosition,
        Angle endEffectorAngle,
        Elevator elevator,
        EndEffector endEffector,
        CoralIntake intake) {
      return endEffector
          .goToCommand(EndEffectorConstants.topLimitCollision)
          .alongWith(elevator.goToCommand(elevatorPosition))
          .andThen(endEffector.goToCommand(endEffectorAngle))
          .andThen(intake.ejectCommand().withTimeout(Seconds.of(1.0)))
          .withName("CoralLevel");
    }

    public static Command scoreCoralLevel4(
        Elevator elevator, EndEffector endEffector, CoralIntake intake) {
      return ReefScapeCommands.Coral.scoreCoral(
              Meters.of(1.145), Degrees.of(-20.5), elevator, endEffector, intake)
          .withName("CoralLevel4");
    }

    public static Command scoreCoralLevel3(
        Elevator elevator, EndEffector endEffector, CoralIntake intake) {
      return ReefScapeCommands.Coral.scoreCoral(
              Meters.of(.58), Degrees.of(-17), elevator, endEffector, intake)
          .withName("CoralLevel3");
    }

    public static Command scoreCoralLevel2(
        Elevator elevator, EndEffector endEffector, CoralIntake intake) {
      return ReefScapeCommands.Coral.scoreCoral(
              Meters.of(0.13), Degrees.of(-17), elevator, endEffector, intake)
          .withName("CoralLevel2");
    }

    public static Command positionCoral(
        Distance elevatorPosition,
        Angle endEffectorAngle,
        Elevator elevator,
        EndEffector endEffector) {
      return endEffector
          .goToCommand(EndEffectorConstants.topLimitCollision)
          .alongWith(elevator.goToCommand(elevatorPosition))
          .withName("PreCoralLevel");
    }

    public static Command positionCoralLevel4(Elevator elevator, EndEffector endEffector) {
      return ReefScapeCommands.Coral.positionCoral(
              Meters.of(1.145), Degrees.of(-20.5), elevator, endEffector)
          .withName("PreCoralLevel4");
    }

    public static Command positionCoralLevel3(Elevator elevator, EndEffector endEffector) {
      return ReefScapeCommands.Coral.positionCoral(
              Meters.of(.58), Degrees.of(-17), elevator, endEffector)
          .withName("PreCoralLevel3");
    }

    public static Command positionCoralLevel2(Elevator elevator, EndEffector endEffector) {
      return ReefScapeCommands.Coral.positionCoral(
              Meters.of(0.13), Degrees.of(-17), elevator, endEffector)
          .withName("PreCoralLevel2");
    }

    public static Command loadCoral(
        Elevator elevator, EndEffector endEffector, CoralIntake intake) {
      return Commands.parallel(
              elevator.goToCommand(ElevatorConstants.bottomLimit),
              endEffector.goToCommand(EndEffectorConstants.topLimit),
              intake.intakeCommand())
          .withName("LoadCoral");
    }

    public static Command goToHumanPlayerAndIntake(
        Drive drive, Elevator elevator, EndEffector endEffector, CoralIntake intake) {
      return PathfindingCommands.driveToNearestHumanPlayer(drive)
          .alongWith(loadCoral(elevator, endEffector, intake))
          .withName("GoToHumanPlayer");
    }
  }

  public static class Algae {
    public static Command loadAlgae(
        Distance elevatorPosition,
        Angle endEffectorAngle,
        Drive drive,
        Elevator elevator,
        EndEffector endEffector,
        AlgaeIntake intake) {
      return PathfindingCommands.driveToStartOf(drive, PathfindingCommands.BLUE_ALGAE_POSES)
          .andThen(
              endEffector
                  .goToCommand(EndEffectorConstants.topLimitCollision)
                  .alongWith(elevator.goToCommand(elevatorPosition)),
              PathfindingCommands.lineupToNearest(drive, PathfindingCommands.BLUE_ALGAE_POSES),
              elevator
                  .goToCommand(elevatorPosition)
                  .andThen(
                      endEffector
                          .goToCommand(endEffectorAngle)
                          .alongWith(new HoldLastPathPlannerPoseCommand(drive))
                          .withDeadline(Commands.waitSeconds(1)),
                      drive
                          .run(() -> drive.runVelocity(new ChassisSpeeds(-0.5, 0.0, 0.0)))
                          .withTimeout(1),
                      drive.stopCommand()))
          .deadlineFor(intake.intakeCommand())
          .withName("LoadAlgae");
    }

    public static Command loadAlgaeAfterCoral(
        Distance elevatorPosition,
        Angle endEffectorAngle,
        Drive drive,
        Elevator elevator,
        EndEffector endEffector,
        AlgaeIntake intake) {
      return PathfindingCommands.driveToEndOf(drive, PathfindingCommands.BLUE_ALGAE_POSES)
          // .alongWith(endEffector.goToCommand(endEffectorAngle))
          .andThen(endEffector.goToCommand(endEffectorAngle))
          .andThen(
              elevator.goToCommand(elevatorPosition),
              drive.run(() -> drive.runVelocity(new ChassisSpeeds(-0.5, 0.0, 0.0))).withTimeout(1),
              drive.stopCommand())
          .deadlineFor(intake.intakeCommand())
          .withName("LoadAlgaeAfterCoral");
    }

    public static Command loadAlgaeLevel3(
        Drive drive, Elevator elevator, EndEffector endEffector, AlgaeIntake intake) {
      return loadAlgae(Meters.of(.81), Degrees.of(-30), drive, elevator, endEffector, intake)
          .withName("AlgaeLevel3");
    }

    public static Command loadAlgaeLevel2(
        Drive drive, Elevator elevator, EndEffector endEffector, AlgaeIntake intake) {
      return loadAlgae(Meters.of(.49), Degrees.of(-30), drive, elevator, endEffector, intake)
          .withName("AlgaeLevel2");
    }

    public static Command loadAlgaeAfterCoralLevel3(
        Drive drive, Elevator elevator, EndEffector endEffector, AlgaeIntake intake) {
      return loadAlgaeAfterCoral(
              Meters.of(.81), Degrees.of(-30), drive, elevator, endEffector, intake)
          .withName("AlgaeAfterCoralLevel3");
    }

    public static Command loadAlgaeAfterCoralLevel2(
        Drive drive, Elevator elevator, EndEffector endEffector, AlgaeIntake intake) {
      return loadAlgaeAfterCoral(
              Meters.of(.49), Degrees.of(-30), drive, elevator, endEffector, intake)
          .withName("AlgaeAfterCoralLevel2");
    }

    public static Command scoreAlgae(
        Elevator elevator, EndEffector endEffector, AlgaeIntake intake) {
      return endEffector
          .goToCommand(EndEffectorConstants.topLimitCollision)
          .andThen(elevator.goToCommand(Meters.zero()))
          .andThen(intake.ejectCommand().withTimeout(Seconds.of(1.0)))
          .withName("ScoreAlgae");
    }

    public static Command goToProcessorAndScore(
        Drive drive, Elevator elevator, EndEffector endEffector, AlgaeIntake intake) {
      return PathfindingCommands.driveToNearestProcessor(drive)
          .andThen(scoreAlgae(elevator, endEffector, intake))
          .withName("GoToProcessor");
    }
  }

  /** Only homes Elevator and End Effector */
  public static Command homeRobot(Elevator elevator, EndEffector endEffector) {
    return elevator
        .goToCommand(ElevatorConstants.bottomLimit)
        .andThen(endEffector.goToCommand(EndEffectorConstants.topLimit))
        .withName("HomeRobot");
  }

  public static Command homeRobotForEnable(
      Elevator elevator, EndEffector endEffector, Climber climber) {
    return climber
        .retractCommand()
        // Put end effector into closed mode on enable
        .alongWith(
            Commands.runOnce(() -> endEffector.setAngle(endEffector.getAngle()), endEffector));
  }

  /** Homes Elevator, End Effector, and Climber */
  public static Command homeRobotFull(Elevator elevator, EndEffector endEffector, Climber climber) {
    return Commands.either(
            homeRobot(elevator, endEffector),
            endEffector
                .goToCommand(EndEffectorConstants.topLimitCollision)
                .andThen(climber.retractCommand())
                .andThen(homeRobot(elevator, endEffector)),
            climber::isHomed)
        .withName("HomeRobotFull");
  }
}
