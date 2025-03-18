package frc.robot.commands;

import com.pathplanner.lib.auto.NamedCommands;
import frc.robot.RobotContainer;
import frc.robot.commands.custom.HoldLastPoseCommand;

public class AutonomousCommands {
  public static void registerNamedCommands(RobotContainer rc) {

    NamedCommands.registerCommand(
        "CoralLevel4",
        new HoldLastPoseCommand(rc.drive)
            .withDeadline(
                ReefScapeCommands.Coral.scoreCoralLevel4(
                    rc.elevator, rc.endEffector, rc.coralIntake)));

    NamedCommands.registerCommand(
        "CoralLevel3",
        new HoldLastPoseCommand(rc.drive)
            .withDeadline(
                ReefScapeCommands.Coral.scoreCoralLevel3(
                    rc.elevator, rc.endEffector, rc.coralIntake)));

    NamedCommands.registerCommand(
        "CoralLevel2",
        new HoldLastPoseCommand(rc.drive)
            .withDeadline(
                ReefScapeCommands.Coral.scoreCoralLevel2(
                    rc.elevator, rc.endEffector, rc.coralIntake)));
    NamedCommands.registerCommand(
        "PreCoralLevel4", ReefScapeCommands.Coral.positionCoralLevel4(rc.elevator, rc.endEffector));

    NamedCommands.registerCommand(
        "PreCoralLevel3", ReefScapeCommands.Coral.positionCoralLevel3(rc.elevator, rc.endEffector));

    NamedCommands.registerCommand(
        "PreCoralLevel2", ReefScapeCommands.Coral.positionCoralLevel2(rc.elevator, rc.endEffector));

    NamedCommands.registerCommand(
        "HumanPlayerCoral",
        new HoldLastPoseCommand(rc.drive)
            .withDeadline(
                ReefScapeCommands.Coral.loadCoral(rc.elevator, rc.endEffector, rc.coralIntake)));

    NamedCommands.registerCommand(
        "AlgaeLoad3",
        new HoldLastPoseCommand(rc.drive)
            .withDeadline(
                ReefScapeCommands.Algae.loadAlgaeLevel3(
                    rc.elevator, rc.endEffector, rc.algaeIntake)));

    NamedCommands.registerCommand(
        "AlgaeLoad2",
        new HoldLastPoseCommand(rc.drive)
            .withDeadline(
                ReefScapeCommands.Algae.loadAlgaeLevel2(
                    rc.elevator, rc.endEffector, rc.algaeIntake)));

    NamedCommands.registerCommand(
        "Home",
        new HoldLastPoseCommand(rc.drive)
            .withDeadline(ReefScapeCommands.homeRobot(rc.elevator, rc.endEffector)));

    NamedCommands.registerCommand(
        "HomeNoHold", ReefScapeCommands.homeRobot(rc.elevator, rc.endEffector));

    NamedCommands.registerCommand("Hold", new HoldLastPoseCommand(rc.drive));
  }
}
