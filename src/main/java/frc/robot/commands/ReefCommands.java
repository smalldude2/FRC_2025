package frc.robot.commands;

import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.intake.algae.AlgaeIntake;
import frc.robot.subsystems.intake.coral.CoralIntake;
import frc.robot.subsystems.intake.end_effector.EndEffector;

public class ReefCommands {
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
}
