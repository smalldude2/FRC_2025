package frc.robot.platforms.reefscape2025.sibling.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.subsystems.endEffector.arm.EndEffectorArm;
import frc.robot.subsystems.groundIntake.GroundIntake;
import frc.robot.subsystems.siblingClimber.SiblingClimber;
import frc.robot.subsystems.siblingElevator.SiblingElevator;

public class ConstraintCommands {
  public static final int safeElevator = 8;
  public static final int safeShoulderUpper = 5;
  public static final int safeShoulderLower = -5;
  public static final int safeShoulder = 0;
  public static final double safeClimber = .25;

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

  public static Command intakeAdjustmentCommand(SiblingElevator elevator, EndEffectorArm arm) {
    return elevator.MoveToPositionCommand(8).andThen(arm.MoveToPositionCommandReverse(0));
  }

  public static Command scoreAdjustmentCommand(
      EndEffectorArm arm,
      SiblingElevator elevator,
      SiblingClimber climber,
      GroundIntake groundIntake) {
    return Commands.sequence(
            isGroundSafe(groundIntake).alongWith(isElevatorSafe(elevator)),
            isArmSafe(arm),
            isClimberSafe(climber))
        .withName("ScoreAdjustment");
  }

  public static Command extendClimber(SiblingClimber climber, double position) {
    return climber.SetUnLock().andThen(new WaitCommand(0.1)).andThen(climber.Extend(position));
  }

  // Please adjust the groundintake position for testing!!
  public static Command retractClimberCommand(
      SiblingClimber siblingClimber, GroundIntake groundIntake, EndEffectorArm arm) {
    return Commands.sequence(
        groundIntake.AdjustForClimbCommand(0.2),
        arm.MoveToPositionCommand(340),
        siblingClimber.Retract(-0.05));
  }
}
