package frc.robot.commands;

import com.pathplanner.lib.auto.NamedCommands;
import frc.robot.RobotContainer;

public class AutonomousCommands {
  public static void registerNamedCommands(RobotContainer rc) {

    NamedCommands.registerCommand(
        "coralLevel4",
        ReefScapeCommands.Coral.scoreCoralLevel4(rc.elevator, rc.endEffector, rc.coralIntake));

    NamedCommands.registerCommand(
        "coralLevel3",
        ReefScapeCommands.Coral.scoreCoralLevel3(rc.elevator, rc.endEffector, rc.coralIntake));

    NamedCommands.registerCommand(
        "coralLevel2",
        ReefScapeCommands.Coral.scoreCoralLevel2(rc.elevator, rc.endEffector, rc.coralIntake));

    NamedCommands.registerCommand(
        "humanPlayerCoral",
        ReefScapeCommands.Coral.loadCoral(rc.elevator, rc.endEffector, rc.coralIntake));

    NamedCommands.registerCommand(
        "algaeLoad3",
        ReefScapeCommands.Algae.loadAlgaeLevel3(rc.elevator, rc.endEffector, rc.algaeIntake));

    NamedCommands.registerCommand(
        "algaeLoad2",
        ReefScapeCommands.Algae.loadAlgaeLevel2(rc.elevator, rc.endEffector, rc.algaeIntake));

    NamedCommands.registerCommand("home", ReefScapeCommands.homeRobot(rc.elevator, rc.endEffector));
  }
}
