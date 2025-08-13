package frc.robot.platforms.reefscape2025.sibling.commands;

import static edu.wpi.first.units.Units.Centimeters;

import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import frc.robot.platforms.reefscape2025.sibling.commands.hold_pose.HoldAdvancePoseCommand;
import frc.robot.platforms.reefscape2025.sibling.commands.hold_pose.HoldLastPathPlannerPoseCommand;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.intake.coral.CoralIntake;
import frc.robot.subsystems.intake.end_effector.EndEffector;

public class AutonomousCommands {
  public static void registerNamedCommands(
      Drive drive, Elevator elevator, EndEffector endEffector, CoralIntake coralIntake) {

    NamedCommands.registerCommand(
        "CoralLevel4",
        new HoldLastPathPlannerPoseCommand(drive)
            .withDeadline(
                ReefScapeCommands.Coral.scoreCoralLevel4(elevator, endEffector, coralIntake)));

    NamedCommands.registerCommand(
        "CoralLevel3",
        new HoldLastPathPlannerPoseCommand(drive)
            .withDeadline(
                ReefScapeCommands.Coral.scoreCoralLevel3(elevator, endEffector, coralIntake)));

    NamedCommands.registerCommand(
        "CoralLevel2",
        new HoldLastPathPlannerPoseCommand(drive)
            .withDeadline(
                ReefScapeCommands.Coral.scoreCoralLevel2(elevator, endEffector, coralIntake)));
    NamedCommands.registerCommand(
        "PreCoralLevel4", ReefScapeCommands.Coral.positionCoralLevel4(elevator, endEffector));

    NamedCommands.registerCommand(
        "PreCoralLevel3", ReefScapeCommands.Coral.positionCoralLevel3(elevator, endEffector));

    NamedCommands.registerCommand(
        "PreCoralLevel2", ReefScapeCommands.Coral.positionCoralLevel2(elevator, endEffector));

    NamedCommands.registerCommand(
        "HumanPlayerCoral",
        new HoldLastPathPlannerPoseCommand(drive)
            .withDeadline(ReefScapeCommands.Coral.loadCoral(elevator, endEffector, coralIntake)));

    // NamedCommands.registerCommand(
    // "AlgaeLoad3",
    // new HoldLastPathPlannerPoseCommand(drive)
    // .withDeadline(
    // ReefScapeCommands.Algae.loadAlgaeLevel3(
    // drive, elevator, endEffector, algaeIntake)));

    // NamedCommands.registerCommand(
    // "AlgaeLoad2",
    // new HoldLastPathPlannerPoseCommand(drive)
    // .withDeadline(
    // ReefScapeCommands.Algae.loadAlgaeLevel2(
    // drive, elevator, endEffector, algaeIntake)));

    NamedCommands.registerCommand(
        "Home",
        new HoldLastPathPlannerPoseCommand(drive)
            .withDeadline(ReefScapeCommands.homeRobot(elevator, endEffector)));

    NamedCommands.registerCommand("HomeNoHold", ReefScapeCommands.homeRobot(elevator, endEffector));

    NamedCommands.registerCommand("Hold", new HoldLastPathPlannerPoseCommand(drive));

    NamedCommands.registerCommand(
        "PushY+",
        new HoldAdvancePoseCommand(
                drive, new Transform2d(Centimeters.zero(), Centimeters.of(40), Rotation2d.kZero))
            .withTimeout(1.0));

    NamedCommands.registerCommand(
        "PushY-",
        new HoldAdvancePoseCommand(
                drive, new Transform2d(Centimeters.zero(), Centimeters.of(-40), Rotation2d.kZero))
            .withTimeout(1.0));
  }
}
