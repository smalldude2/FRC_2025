package frc.robot.commands;

import com.pathplanner.lib.auto.NamedCommands;
import frc.robot.RobotContainer;

public class AutonomousCommands {
  public static void registerNamedCommands(RobotContainer rc) {

    NamedCommands.registerCommand(
        "CoralLevel4",
        new HoldLastPose(rc.drive)
            .withDeadline(
                ReefScapeCommands.Coral.scoreCoralLevel4(
                    rc.elevator, rc.endEffector, rc.coralIntake)));

    NamedCommands.registerCommand(
        "CoralLevel3",
        new HoldLastPose(rc.drive)
            .withDeadline(
                ReefScapeCommands.Coral.scoreCoralLevel3(
                    rc.elevator, rc.endEffector, rc.coralIntake)));

    NamedCommands.registerCommand(
        "CoralLevel2",
        new HoldLastPose(rc.drive)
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
        new HoldLastPose(rc.drive)
            .withDeadline(
                ReefScapeCommands.Coral.loadCoral(rc.elevator, rc.endEffector, rc.coralIntake)));

    NamedCommands.registerCommand(
        "AlgaeLoad3",
        new HoldLastPose(rc.drive)
            .withDeadline(
                ReefScapeCommands.Algae.loadAlgaeLevel3(
                    rc.elevator, rc.endEffector, rc.algaeIntake)));

    NamedCommands.registerCommand(
        "AlgaeLoad2",
        new HoldLastPose(rc.drive)
            .withDeadline(
                ReefScapeCommands.Algae.loadAlgaeLevel2(
                    rc.elevator, rc.endEffector, rc.algaeIntake)));

    NamedCommands.registerCommand(
        "Home",
        new HoldLastPose(rc.drive)
            .withDeadline(ReefScapeCommands.homeRobot(rc.elevator, rc.endEffector)));

    NamedCommands.registerCommand(
        "HomeNoHold", ReefScapeCommands.homeRobot(rc.elevator, rc.endEffector));

    NamedCommands.registerCommand("Hold", new HoldLastPose(rc.drive));
  }
}
