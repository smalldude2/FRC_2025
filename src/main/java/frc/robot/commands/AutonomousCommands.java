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
        rc.drive
            .stopCommand()
            .andThen(
                ReefScapeCommands.Coral.scoreCoralLevel3(
                    rc.elevator, rc.endEffector, rc.coralIntake)));

    NamedCommands.registerCommand(
        "CoralLevel2",
        rc.drive
            .stopCommand()
            .andThen(
                ReefScapeCommands.Coral.scoreCoralLevel2(
                    rc.elevator, rc.endEffector, rc.coralIntake)));

    NamedCommands.registerCommand(
        "HumanPlayerCoral",
        rc.drive
            .stopCommand()
            .andThen(
                ReefScapeCommands.Coral.loadCoral(rc.elevator, rc.endEffector, rc.coralIntake)));

    NamedCommands.registerCommand(
        "AlgaeLoad3",
        rc.drive
            .stopCommand()
            .andThen(
                ReefScapeCommands.Algae.loadAlgaeLevel3(
                    rc.elevator, rc.endEffector, rc.algaeIntake)));

    NamedCommands.registerCommand(
        "AlgaeLoad2",
        rc.drive
            .stopCommand()
            .andThen(
                ReefScapeCommands.Algae.loadAlgaeLevel2(
                    rc.elevator, rc.endEffector, rc.algaeIntake)));

    NamedCommands.registerCommand(
        "Home",
        new HoldLastPose(rc.drive)
            .withDeadline(ReefScapeCommands.homeRobot(rc.elevator, rc.endEffector)));
  }
}
