package frc.robot.commands;

import com.pathplanner.lib.auto.NamedCommands;

import frc.robot.RobotContainer;

public class AutonomousCommands {
  public static void registerNamedCommands(RobotContainer rc) {
    NamedCommands.registerCommand("coralLevel4", ReefScapeCommands.Coral.scoreCoralLevel4(rc.elevator, rc.endEffector, rc.coralIntake));
    NamedCommands.registerCommand("algaeLoad3",  ReefScapeCommands.Algae.scoreAlgaeLevel3(rc.elevator, rc.endEffector, rc.algaeIntake));
    NamedCommands.registerCommand("homeAll", ReefScapeCommands.homeRobot(rc.elevator, rc.endEffector));
   // NamedCommands.registerCommand("humanPlayerCoral", ReefScapeCommands.);
  }
}
