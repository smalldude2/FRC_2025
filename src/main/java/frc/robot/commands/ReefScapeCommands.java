package frc.robot.commands;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj2.command.Command;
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
          .goToCommand(endEffectorAngle)
          .andThen(elevator.goToCommand(elevatorPosition))
          .andThen(intake.ejectCommand().withTimeout(Seconds.of(1.0)));
    }

    public static Command scoreCoralLevel4(
        Elevator elevator, EndEffector endEffector, CoralIntake intake) {
      return ReefScapeCommands.Coral.scoreCoral(
          Meters.of(1.208), Degrees.of(-17), elevator, endEffector, intake);
    }

    public static Command scoreCoralLevel3(
        Elevator elevator, EndEffector endEffector, CoralIntake intake) {
      return ReefScapeCommands.Coral.scoreCoral(
          Meters.of(.63), Degrees.of(-17), elevator, endEffector, intake);
    }

    public static Command scoreCoralLevel2(
        Elevator elevator, EndEffector endEffector, CoralIntake intake) {
      return ReefScapeCommands.Coral.scoreCoral(
          Meters.of(0.18), Degrees.of(-17), elevator, endEffector, intake);
    }
  }

  public static class Algae {
    public static Command scoreAlgae(
        Distance elevatorPosition,
        Angle endEffectorAngle,
        Elevator elevator,
        EndEffector endEffector,
        AlgaeIntake intake) {
      return endEffector
          .goToCommand(endEffectorAngle)
          .andThen(elevator.goToCommand(elevatorPosition))
          .andThen(intake.ejectCommand().withTimeout(Seconds.of(1.0)));
    }

    public static Command scoreAlgaeLevel3(
        Elevator elevator, EndEffector endEffector, AlgaeIntake intake) {
      return endEffector
          .goToCommand(Degrees.of(-5))
          .andThen(
              elevator
                  .goToCommand(Meters.of(.96))
                  .andThen(endEffector.goToCommand(Degrees.of(-30)))
                  .andThen(intake.intakeCommand())
                  .andThen(endEffector.goToCommand(Degrees.of(-20))));
    }

    public static Command scoreAlgaeLevel2(
        Elevator elevator, EndEffector endEffector, AlgaeIntake intake) {
      return endEffector
          .goToCommand(Degrees.of(-5))
          .andThen(
              elevator
                  .goToCommand(Meters.of(.56))
                  .andThen(endEffector.goToCommand(Degrees.of(-30)))
                  .andThen(intake.intakeCommand())
                  .andThen(endEffector.goToCommand(Degrees.of(-20))));
    }
  }

  public static Command homeRobot(Elevator elevator, EndEffector endEffector) {
    return elevator
        .goToCommand(Meters.of(0))
        .andThen(endEffector.goToCommand(EndEffectorConstants.topLimit));
  }

  public static Command goToHumanPlayer(
      Drive drive, Elevator elevator, EndEffector endEffector, CoralIntake intake) {
    return PathfindingCommands.driveToNearestHumanPlayer(drive)
        .alongWith(
            elevator.goToCommand(Meters.of(.0)),
            endEffector.goToCommand(EndEffectorConstants.topLimit),
            intake.intakeCommand());
  }

  public static Command scoreProcessor(Drive drive, AlgaeIntake intake) {
    return PathfindingCommands.driveToNearestProcessor(drive).andThen(intake.ejectCommand());
  }
}
