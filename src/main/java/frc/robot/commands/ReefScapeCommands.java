package frc.robot.commands;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.climber.Climber;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.elevator.Elevator;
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
          .goToCommand(EndEffectorConstants.topLimitColision)
          .alongWith(elevator.goToCommand(elevatorPosition))
          .andThen(endEffector.goToCommand(endEffectorAngle))
          .andThen(intake.ejectCommand().withTimeout(Seconds.of(1.0)))
          .withName("CoralLevel");
    }

    public static Command scoreCoralLevel4(
        Elevator elevator, EndEffector endEffector, CoralIntake intake) {
      return ReefScapeCommands.Coral.scoreCoral(
              Meters.of(1.208), Degrees.of(-20.5), elevator, endEffector, intake)
          .withName("CoralLevel4");
    }

    public static Command scoreCoralLevel3(
        Elevator elevator, EndEffector endEffector, CoralIntake intake) {
      return ReefScapeCommands.Coral.scoreCoral(
              Meters.of(.63), Degrees.of(-17), elevator, endEffector, intake)
          .withName("CoralLevel3");
    }

    public static Command scoreCoralLevel2(
        Elevator elevator, EndEffector endEffector, CoralIntake intake) {
      return ReefScapeCommands.Coral.scoreCoral(
              Meters.of(0.18), Degrees.of(-17), elevator, endEffector, intake)
          .withName("CoralLevel2");
    }

    public static Command positionCoral(
        Distance elevatorPosition,
        Angle endEffectorAngle,
        Elevator elevator,
        EndEffector endEffector) {
      return endEffector
          .goToCommand(EndEffectorConstants.topLimitColision)
          .alongWith(elevator.goToCommand(elevatorPosition))
          .withName("PreCoralLevel");
    }

    public static Command positionCoralLevel4(Elevator elevator, EndEffector endEffector) {
      return ReefScapeCommands.Coral.positionCoral(
              Meters.of(1.208), Degrees.of(-20.5), elevator, endEffector)
          .withName("PreCoralLevel4");
    }

    public static Command positionCoralLevel3(Elevator elevator, EndEffector endEffector) {
      return ReefScapeCommands.Coral.positionCoral(
              Meters.of(.63), Degrees.of(-17), elevator, endEffector)
          .withName("PreCoralLevel3");
    }

    public static Command positionCoralLevel2(Elevator elevator, EndEffector endEffector) {
      return ReefScapeCommands.Coral.positionCoral(
              Meters.of(0.18), Degrees.of(-17), elevator, endEffector)
          .withName("PreCoralLevel2");
    }

    public static Command loadCoral(
        Elevator elevator, EndEffector endEffector, CoralIntake intake) {
      return Commands.parallel(
              elevator.goToCommand(Meters.of(.0)),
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
        Elevator elevator,
        EndEffector endEffector,
        AlgaeIntake intake) {
      return endEffector
          .goToCommand(endEffectorAngle)
          .andThen(elevator.goToCommand(elevatorPosition))
          .andThen(intake.intakeCommand().withTimeout(Seconds.of(1.0)))
          .withName("AlgaeLevel");
    }

    public static Command loadAlgaeLevel3(
        Elevator elevator, EndEffector endEffector, AlgaeIntake intake) {
      return endEffector
          .goToCommand(Degrees.of(-5))
          .andThen(
              elevator
                  .goToCommand(Meters.of(.96))
                  .andThen(endEffector.goToCommand(Degrees.of(-30)))
                  .andThen(intake.intakeCommand())
                  .andThen(endEffector.goToCommand(Degrees.of(-20))))
          .withName("AlgaeLevel3");
    }

    public static Command loadAlgaeLevel2(
        Elevator elevator, EndEffector endEffector, AlgaeIntake intake) {
      return endEffector
          .goToCommand(Degrees.of(-5))
          .andThen(
              elevator
                  .goToCommand(Meters.of(.56))
                  .andThen(endEffector.goToCommand(Degrees.of(-30)))
                  .andThen(intake.intakeCommand())
                  .andThen(endEffector.goToCommand(Degrees.of(-20))))
          .withName("AlgaeLevel2");
    }

    public static Command scoreAlgae(
        Elevator elevator, EndEffector endEffector, AlgaeIntake intake) {
      return endEffector
          .goToCommand(EndEffectorConstants.topLimitColision)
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
        .goToCommand(Meters.of(0))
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
                .goToCommand(EndEffectorConstants.topLimitColision)
                .andThen(climber.retractCommand())
                .andThen(homeRobot(elevator, endEffector)),
            climber::isHomed)
        .withName("HomeRobotFull");
  }
}
