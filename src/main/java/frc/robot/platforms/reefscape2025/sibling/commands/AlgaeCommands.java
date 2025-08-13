package frc.robot.platforms.reefscape2025.sibling.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.endEffector.arm.EndEffectorArm;
import frc.robot.subsystems.endEffector.intake.EndEffectorIntake;
import frc.robot.subsystems.siblingElevator.SiblingElevator;

public class AlgaeCommands extends Command {

  EndEffectorIntake endEffector;
  SiblingElevator elevator;
  EndEffectorArm arm;

  boolean isAlgaePresent = false;
}
