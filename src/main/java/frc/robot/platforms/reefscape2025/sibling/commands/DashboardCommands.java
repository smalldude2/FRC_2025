package frc.robot.platforms.reefscape2025.sibling.commands;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.platforms.reefscape2025.sibling.Robot;

public class DashboardCommands {
  public static void registerDashboardCommands(Robot rc) {
    SmartDashboard.putData("Command Scheduler", CommandScheduler.getInstance());

    SmartDashboard.putData(
        "Commands/Drive/NearestCoralRight",
        PathfindingCommands.driveToNearestCoralRightL4(rc.drive));
    SmartDashboard.putData(
        "Commands/Drive/NearestCoralLeft", PathfindingCommands.driveToNearestCoralLeftL4(rc.drive));
    SmartDashboard.putData(
        "Commands/Drive/NearestAlgae", PathfindingCommands.driveToNearestAlgae(rc.drive));
    SmartDashboard.putData(
        "Commands/Drive/NearestHumanPlayer",
        PathfindingCommands.driveToNearestHumanPlayer(rc.drive));
    SmartDashboard.putData(
        "Commands/Drive/NearestProcessor", PathfindingCommands.driveToNearestProcessor(rc.drive));
    SmartDashboard.putData(
        "Commands/Drive/NearestBarge", PathfindingCommands.driveToNearestBarge(rc.drive));

    SmartDashboard.putData(
        "Commands/Home/HomeRobot", ReefScapeCommands.homeRobot(rc.elevator, rc.endEffector));
    SmartDashboard.putData(
        "Commands/Home/HomeRobotFull",
        ReefScapeCommands.homeRobotFull(rc.elevator, rc.endEffector, rc.climber));
    SmartDashboard.putData(
        "Commands/Home/HomeRobotEnable",
        ReefScapeCommands.homeRobotForEnable(rc.elevator, rc.endEffector, rc.climber));
    SmartDashboard.putData("Commands/Home/HomeElevator", rc.elevator.homeBlockingCommand());

    SmartDashboard.putData(
        "Commands/Coral/ScoreLevel4",
        ReefScapeCommands.Coral.scoreCoralLevel4(rc.elevator, rc.endEffector, rc.coralIntake));
    SmartDashboard.putData(
        "Commands/Coral/ScoreLevel3",
        ReefScapeCommands.Coral.scoreCoralLevel3(rc.elevator, rc.endEffector, rc.coralIntake));
    SmartDashboard.putData(
        "Commands/Coral/ScoreLevel2",
        ReefScapeCommands.Coral.scoreCoralLevel2(rc.elevator, rc.endEffector, rc.coralIntake));

    SmartDashboard.putData(
        "Commands/Coral/PreScoreLevel4",
        ReefScapeCommands.Coral.positionCoralLevel4(rc.elevator, rc.endEffector));
    SmartDashboard.putData(
        "Commands/Coral/PreScoreLevel3",
        ReefScapeCommands.Coral.positionCoralLevel3(rc.elevator, rc.endEffector));
    SmartDashboard.putData(
        "Commands/Coral/PreScoreLevel2",
        ReefScapeCommands.Coral.positionCoralLevel2(rc.elevator, rc.endEffector));

    SmartDashboard.putData(
        "Commands/Coral/Load",
        ReefScapeCommands.Coral.loadCoral(rc.elevator, rc.endEffector, rc.coralIntake));
    SmartDashboard.putData(
        "Commands/Coral/LoadWithDrive",
        ReefScapeCommands.Coral.goToHumanPlayerAndIntake(
            rc.drive, rc.elevator, rc.endEffector, rc.coralIntake));

    SmartDashboard.putData(
        "Commands/Algae/LoadLevel3",
        ReefScapeCommands.Algae.loadAlgaeLevel3(
            rc.drive, rc.elevator, rc.endEffector, rc.algaeIntake));
    SmartDashboard.putData(
        "Commands/Algae/LoadLevel2",
        ReefScapeCommands.Algae.loadAlgaeLevel2(
            rc.drive, rc.elevator, rc.endEffector, rc.algaeIntake));
    SmartDashboard.putData(
        "Commands/Algae/Score",
        ReefScapeCommands.Algae.scoreAlgae(rc.elevator, rc.endEffector, rc.algaeIntake));
    SmartDashboard.putData(
        "Commands/Algae/ScoreWithDrive",
        ReefScapeCommands.Algae.goToProcessorAndScore(
            rc.drive, rc.elevator, rc.endEffector, rc.algaeIntake));
  }
}
