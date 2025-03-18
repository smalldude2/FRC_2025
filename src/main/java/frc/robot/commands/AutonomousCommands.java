package frc.robot.commands;

import static edu.wpi.first.units.Units.Centimeters;

import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import frc.robot.RobotContainer;
import frc.robot.commands.hold_pose.HoldAdvancePoseCommand;
import frc.robot.commands.hold_pose.HoldLastPathPlannerPoseCommand;

public class AutonomousCommands {
  public static void registerNamedCommands(RobotContainer rc) {

    NamedCommands.registerCommand(
        "CoralLevel4",
        new HoldLastPathPlannerPoseCommand(rc.drive)
            .withDeadline(
                ReefScapeCommands.Coral.scoreCoralLevel4(
                    rc.elevator, rc.endEffector, rc.coralIntake)));

    NamedCommands.registerCommand(
        "CoralLevel3",
        new HoldLastPathPlannerPoseCommand(rc.drive)
            .withDeadline(
                ReefScapeCommands.Coral.scoreCoralLevel3(
                    rc.elevator, rc.endEffector, rc.coralIntake)));

    NamedCommands.registerCommand(
        "CoralLevel2",
        new HoldLastPathPlannerPoseCommand(rc.drive)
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
        new HoldLastPathPlannerPoseCommand(rc.drive)
            .withDeadline(
                ReefScapeCommands.Coral.loadCoral(rc.elevator, rc.endEffector, rc.coralIntake)));

    NamedCommands.registerCommand(
        "AlgaeLoad3",
        new HoldLastPathPlannerPoseCommand(rc.drive)
            .withDeadline(
                ReefScapeCommands.Algae.loadAlgaeLevel3(
                    rc.elevator, rc.endEffector, rc.algaeIntake)));

    NamedCommands.registerCommand(
        "AlgaeLoad2",
        new HoldLastPathPlannerPoseCommand(rc.drive)
            .withDeadline(
                ReefScapeCommands.Algae.loadAlgaeLevel2(
                    rc.elevator, rc.endEffector, rc.algaeIntake)));

    NamedCommands.registerCommand(
        "Home",
        new HoldLastPathPlannerPoseCommand(rc.drive)
            .withDeadline(ReefScapeCommands.homeRobot(rc.elevator, rc.endEffector)));

    NamedCommands.registerCommand(
        "HomeNoHold", ReefScapeCommands.homeRobot(rc.elevator, rc.endEffector));

    NamedCommands.registerCommand("Hold", new HoldLastPathPlannerPoseCommand(rc.drive));

    NamedCommands.registerCommand(
        "PushY+",
        new HoldAdvancePoseCommand(
                rc.drive, new Transform2d(Centimeters.zero(), Centimeters.of(40), Rotation2d.kZero))
            .withTimeout(1.0));

    NamedCommands.registerCommand(
        "PushY-",
        new HoldAdvancePoseCommand(
                rc.drive,
                new Transform2d(Centimeters.zero(), Centimeters.of(-40), Rotation2d.kZero))
            .withTimeout(1.0));
  }
}
